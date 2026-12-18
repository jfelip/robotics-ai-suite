// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "intel_peg_node/intel_peg_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "intel_peg_node/node_utils.hpp"

namespace policy_execution_guardrails {
namespace {

using intel_peg::ChainDescription;
using intel_peg::CollisionGeometryDescription;
using intel_peg::FclGeometryType;

constexpr int kMeshGeometryType = static_cast<int>(FclGeometryType::kMesh);

// Empty means "no limit"; otherwise one finite positive value per joint.
Eigen::VectorXd ReadJointLimitVector(const std::vector<double> &values,
                                     const char *name, const int num_dof) {
  if (values.empty()) {
    return Eigen::VectorXd();
  }
  if (static_cast<int>(values.size()) != num_dof ||
      !std::all_of(values.begin(), values.end(), [](const double value) {
        return std::isfinite(value) && value > 0.0;
      })) {
    throw std::invalid_argument(
        std::string(name) +
        " must be empty or contain one finite positive value per joint");
  }
  return Eigen::Map<const Eigen::VectorXd>(values.data(), num_dof);
}

// Lowers the upper limits of the joints with a negative cap; the URDF limit is never raised.
void ApplyUpperLimitCaps(const std::vector<double> &caps, const int num_dof,
                         ChainDescription *description) {
  if (caps.empty()) {
    return;
  }
  if (static_cast<int>(caps.size()) != num_dof) {
    throw std::invalid_argument(
        "peg_joint_upper_limit_caps must be empty or contain one value per joint");
  }
  for (int index = 0; index < num_dof; ++index) {
    const double cap = caps[static_cast<std::size_t>(index)];
    if (cap < 0.0) {
      description->q_max[index] = std::min(description->q_max[index], cap);
    }
  }
}

void ApplyRestingPositions(const std::vector<double> &values, const int num_dof,
                           ChainDescription *description) {
  if (values.empty()) {
    return;
  }
  if (static_cast<int>(values.size()) != num_dof) {
    throw std::invalid_argument(
        "joint_resting_positions must be empty or contain one value per joint");
  }
  for (int index = 0; index < num_dof; ++index) {
    description->q_mid[index] = values[static_cast<std::size_t>(index)];
  }
}

} // namespace

IntelPegNode::IntelPegNode()
    : Node("intel_peg"),
      params_(DeclareAndLoadParameters(*this)),
      control_rate_(static_cast<double>(params_.control.rate)) {
  enable_esdf_subscription_.store(params_.esdf.enable_subscription);
  if (params_.trace.enabled) {
    trace_path_ = MakeTracePath();
  }
  ChainDescription description = intel_peg::BuildChainDescription(
      params_.robot.urdf_path, params_.robot.base_frame,
      params_.robot.ee_frame);
  LoadRobotModel(&description);
  RegisterCollisionGeometry(description);
  ConfigureCollisionFilters();
  CreateController(description);
  CreateRosInterfaces();
  std::cout << FormatEffectiveConfiguration(*this) << std::flush;
  RCLCPP_INFO(get_logger(), "Intel PEG IK ready: %d DOF, %s -> %s, %.1f Hz",
              static_cast<int>(joint_names_.size()),
              params_.robot.base_frame.c_str(), params_.robot.ee_frame.c_str(),
              control_rate_);
  // Pin the executor thread now so worker threads it spawns later inherit the
  // background CPU set; the control thread overrides itself in ControlLoop().
  ApplyExecutorThreadAffinity();
  InitializeAttachmentState(description);
  control_thread_ = std::thread(&IntelPegNode::ControlLoop, this);
  if (params_.trace.enabled) {
    trace_thread_ = std::thread(&IntelPegNode::TraceLoop, this);
  }
}

IntelPegNode::~IntelPegNode() {
  stop_control_thread_.store(true);
  if (control_thread_.joinable()) {
    control_thread_.join();
  }
  {
    std::lock_guard<std::mutex> lock(trace_mutex_);
    stop_trace_thread_ = true;
  }
  trace_condition_.notify_one();
  if (trace_thread_.joinable()) {
    trace_thread_.join();
  }
}

void IntelPegNode::LoadRobotModel(ChainDescription *description) {
  source_links_ = intel_peg::BuildCollisionSourceLinks(*description);
  collision_checker_.ConfigureSourceLinks(source_links_);
  std::vector<int> finger_links;
  for (int index = 0; index < static_cast<int>(source_links_.size()); ++index) {
    if (source_links_[index].name.find("finger") != std::string::npos) {
      finger_links.push_back(index);
    }
  }
  collision_checker_.SetEnvironmentMinDistanceOverride(
      finger_links, params_.collision.finger_env_min_distance);
  RCLCPP_INFO(get_logger(), "Finger clearance: %zu finger links, min distance %.3f m",
              finger_links.size(), params_.collision.finger_env_min_distance);
  joint_names_ = description->joint_names;
  const int num_dof = static_cast<int>(joint_names_.size());
  q_ = Eigen::VectorXd::Zero(num_dof);
  q_dot_ = Eigen::VectorXd::Zero(num_dof);
  joint_velocity_command_ = Eigen::VectorXd::Zero(num_dof);
  twist_ = Eigen::VectorXd::Zero(6);
  ApplyRestingPositions(params_.joint_limits.resting_positions, num_dof,
                        description);
  ApplyUpperLimitCaps(params_.joint_limits.upper_limit_caps, num_dof, description);
  if (!params_.solver.controller.null_space_joint_weights.empty() &&
      static_cast<int>(params_.solver.controller.null_space_joint_weights.size()) != num_dof) {
    throw std::invalid_argument(
        "peg_null_space_joint_weights must be empty or contain one value per joint");
  }
  chain_ = std::make_unique<intel_peg::KinematicChain>(
      description->origin_transforms, description->joint_axes,
      description->joint_types, description->actuated_indices,
      description->q_index_by_joint, description->mimic_driver_indices,
      description->mimic_multipliers, description->mimic_offsets);
}

void IntelPegNode::RegisterCollisionGeometry(
    const ChainDescription &description) {
  std::unordered_map<std::string, int> source_index_by_name;
  for (int index = 0; index < static_cast<int>(source_links_.size()); ++index) {
    source_index_by_name.emplace(source_links_[index].name, index);
  }
  int robot_geometry_index = 0;
  int obstacle_geometry_index = 0;
  for (std::size_t geometry_index = 0;
       geometry_index < description.collision_geometries.size();
       ++geometry_index) {
    const auto &geometry = description.collision_geometries[geometry_index];
    // Production geometry identity must match exactly, without aliases.
    const int source_index = source_index_by_name.at(geometry.source_link_name);
    if (geometry.static_obstacle) {
      RegisterStaticObstacle(geometry, obstacle_geometry_index++, source_index);
    } else {
      RegisterRobotGeometry(geometry, geometry_index, robot_geometry_index++,
                            source_index);
    }
  }
  RCLCPP_INFO(get_logger(), "Loaded %zu robot and %zu static collision geometries",
              static_cast<std::size_t>(robot_geometry_index),
              static_cast<std::size_t>(obstacle_geometry_index));
}

void IntelPegNode::RegisterStaticObstacle(
    const CollisionGeometryDescription &geometry,
    const int obstacle_geometry_index, const int source_index) {
  const Eigen::Matrix4d world_transform =
      geometry.world_transform * geometry.local_transform;
  if (geometry.geometry_type == kMeshGeometryType) {
    collision_checker_.AddObstacleMesh(world_transform, geometry.vertices,
                                       geometry.faces);
  } else {
    collision_checker_.AddObstaclePrimitive(
        geometry.geometry_type, MatrixToPoseXyzw(world_transform),
        geometry.size, geometry.radius, geometry.length);
  }
  collision_checker_.SetObstacleGeometrySource(obstacle_geometry_index,
                                              source_index);
  obstacle_names_.push_back(geometry.source_link_name);
}

void IntelPegNode::RegisterRobotGeometry(
    const CollisionGeometryDescription &geometry,
    const std::size_t description_index, const int robot_geometry_index,
    const int source_index) {
  const Eigen::Matrix4d local_transform =
      geometry.moving_attachment
          ? Eigen::Matrix4d(geometry.attachment_joint_origin *
                            geometry.local_transform)
          : geometry.local_transform;
  if (geometry.geometry_type == kMeshGeometryType) {
    collision_checker_.AddRobotMesh(geometry.link_index, local_transform,
                                    geometry.vertices, geometry.faces);
  } else {
    collision_checker_.AddRobotPrimitive(
        geometry.link_index, geometry.geometry_type, local_transform,
        geometry.size, geometry.radius, geometry.length);
  }
  collision_checker_.SetRobotGeometrySource(robot_geometry_index, source_index);
  if (!geometry.attachment_path.empty()) {
    attached_geometry_.emplace_back(robot_geometry_index, description_index);
  }
}

std::vector<int> IntelPegNode::ResolveSourceLinks(
    const std::vector<std::string> &names, const char *parameter_name) const {
  std::vector<int> indices;
  indices.reserve(names.size());
  for (const auto &name : names) {
    indices.push_back(intel_peg::ResolveCollisionSourceLink(
        source_links_, name, parameter_name));
  }
  return indices;
}

void IntelPegNode::ConfigureCollisionFilters() {
  collision_checker_.SetEsdfExcludedSourceLinkIndices(ResolveSourceLinks(
      params_.esdf.collision_excluded_links, "esdf_collision_excluded_links"));
  collision_checker_.SetEsdfPrioritySourceLinkIndices(ResolveSourceLinks(
      params_.esdf.high_priority_links, "esdf_mesh_high_priority_links"));
  const auto disabled_pairs_json =
      nlohmann::json::parse(params_.collision.disabled_pairs_json);
  if (!disabled_pairs_json.is_array()) {
    throw std::invalid_argument("disabled_collision_pairs must be an array");
  }
  std::vector<std::pair<int, int>> disabled_pairs;
  for (const auto &pair : disabled_pairs_json) {
    if (!pair.is_array() || pair.size() != 2) {
      throw std::invalid_argument(
          "disabled_collision_pairs entries must contain two link names");
    }
    const auto indices = ResolveSourceLinks(
        pair.get<std::vector<std::string>>(), "disabled_collision_pairs");
    disabled_pairs.emplace_back(indices[0], indices[1]);
  }
  collision_checker_.SetDisabledSelfCollisionSourcePairs(disabled_pairs);
}

void IntelPegNode::CreateController(const ChainDescription &description) {
  const int num_dof = static_cast<int>(joint_names_.size());
  const Eigen::VectorXd acceleration_limits = ReadJointLimitVector(
      params_.joint_limits.acceleration_limits,
      "peg_max_joint_acceleration_limits", num_dof);
  const Eigen::VectorXd jerk_limits = ReadJointLimitVector(
      params_.joint_limits.jerk_limits, "peg_max_joint_jerk_limits", num_dof);
  controller_ = std::make_unique<intel_peg::PegController>(
      description.q_min, description.q_max, description.v_max,
      description.q_mid, acceleration_limits, jerk_limits,
      params_.solver.controller, params_.solver.dense_qp, params_.solver.cbf);
  esdf_buffer_ = std::make_shared<intel_peg::DoubleBufferedEsdf>();
  esdf_buffer_->SetExpectedConfiguration(
      static_cast<std::uint64_t>(params_.esdf.configuration_id));
  if (params_.esdf.enable_subscription) {
    controller_->SetEsdfBuffer(esdf_buffer_);
  }
}

void IntelPegNode::CreateRosInterfaces() {
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  CreateCallbackGroups();
  CreateEsdfSubscription();
  publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      params_.interfaces.joint_velocity_output_topic, 1);
  CreateCollisionServices();
  CreateActivationServices();
  CreateStateInterfaces();
  CreateInputSubscriptions();
  CreateDiagnosticsInterfaces();
}

void IntelPegNode::CreateCallbackGroups() {
  const auto create_group = [this]() {
    return create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  };
  state_callback_group_ = create_group();
  twist_callback_group_ = create_group();
  joint_velocity_callback_group_ = create_group();
  esdf_callback_group_ = create_group();
  diagnostics_callback_group_ = create_group();
}

void IntelPegNode::CreateEsdfSubscription() {
  rclcpp::SubscriptionOptions options;
  options.callback_group = esdf_callback_group_;
  esdf_subscription_ = create_subscription<tsdf_esdf_msgs::msg::EsdfProduct>(
      params_.interfaces.esdf_volume_topic, rclcpp::QoS(1).reliable(),
      [this](tsdf_esdf_msgs::msg::EsdfProduct::ConstSharedPtr product) {
        OnEsdfProduct(*product);
      },
      options);
}

void IntelPegNode::CreateCollisionServices() {
  add_collision_service_ = create_service<AddCollisionConstraint>(
      "~/add_collision",
      [this](const std::shared_ptr<AddCollisionConstraint::Request> request,
             std::shared_ptr<AddCollisionConstraint::Response> response) {
        AddCollision(*request, *response);
      });
  remove_collision_service_ = create_service<RemoveCollisionConstraint>(
      "~/remove_collision",
      [this](const std::shared_ptr<RemoveCollisionConstraint::Request> request,
             std::shared_ptr<RemoveCollisionConstraint::Response> response) {
        RemoveCollision(*request, *response);
      });
  update_collision_pose_service_ = create_service<UpdateCollisionPose>(
      "~/update_collision_pose",
      [this](const std::shared_ptr<UpdateCollisionPose::Request> request,
             std::shared_ptr<UpdateCollisionPose::Response> response) {
        UpdateCollisionPoseByName(*request, *response);
      });
}

void IntelPegNode::CreateActivationServices() {
  activate_service_ = create_service<SetBool>(
      params_.interfaces.activate_service,
      [this](const std::shared_ptr<SetBool::Request> request,
             std::shared_ptr<SetBool::Response> response) {
        OnActivationRequest(*request, *response);
      });
  esdf_enable_service_ = create_service<SetBool>(
      params_.interfaces.esdf_enable_service,
      [this](const std::shared_ptr<SetBool::Request> request,
             std::shared_ptr<SetBool::Response> response) {
        OnEsdfEnableRequest(*request, *response);
      },
      rclcpp::ServicesQoS(), esdf_callback_group_);
}

void IntelPegNode::CreateStateInterfaces() {
  state_publisher_ = create_publisher<std_msgs::msg::Bool>(
      params_.interfaces.state_topic,
      rclcpp::QoS(1).reliable().transient_local());
  state_timer_ = create_wall_timer(std::chrono::milliseconds(100),
                                   [this]() { PublishState(); });
}

void IntelPegNode::CreateInputSubscriptions() {
  using sensor_msgs::msg::JointState;
  const InterfaceParameters &interfaces = params_.interfaces;
  rclcpp::SubscriptionOptions state_options;
  state_options.callback_group = state_callback_group_;
  const auto on_joint_state = [this](JointState::ConstSharedPtr message) {
    OnJointState(*message);
  };
  // Best-effort keep-last-1: always take the freshest state and never a
  // reliable-retransmitted backlog, which otherwise arrives in bursts and
  // stalls the control loop with stale-then-batched joint states.
  joint_state_subscription_ = create_subscription<JointState>(
      interfaces.joint_state_topic, rclcpp::QoS(1).best_effort(),
      on_joint_state, state_options);
  if (!interfaces.attachment_joint_state_topic.empty() &&
      interfaces.attachment_joint_state_topic != interfaces.joint_state_topic) {
    attachment_joint_state_subscription_ = create_subscription<JointState>(
        interfaces.attachment_joint_state_topic, rclcpp::QoS(1),
        on_joint_state, state_options);
  }
  if (params_.control.input_mode != InputMode::kJointVelocity) {
    rclcpp::SubscriptionOptions twist_options;
    twist_options.callback_group = twist_callback_group_;
    twist_subscription_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        interfaces.twist_input_topic, rclcpp::QoS(1),
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr message) {
          OnTwist(*message);
        },
        twist_options);
  }
  if (params_.control.input_mode != InputMode::kTwist) {
    rclcpp::SubscriptionOptions joint_velocity_options;
    joint_velocity_options.callback_group = joint_velocity_callback_group_;
    joint_velocity_subscription_ =
        create_subscription<std_msgs::msg::Float64MultiArray>(
            interfaces.joint_velocity_input_topic, rclcpp::QoS(1),
            [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr message) {
              OnJointVelocity(*message);
            },
            joint_velocity_options);
  }
}

void IntelPegNode::CreateDiagnosticsInterfaces() {
  diagnostics_publisher_ =
      create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
          "runtime_diagnostics", rclcpp::QoS(1).reliable());
  influence_publisher_ = create_publisher<
      policy_execution_guardrails_msgs::msg::ConstraintInfluenceArray>(
      "constraint_influences", rclcpp::QoS(1).reliable());
  const std::chrono::duration<double> diagnostics_period(
      1.0 / params_.diagnostics.rate);
  diagnostics_timer_ = create_wall_timer(
      diagnostics_period, [this]() { PublishDiagnostics(); },
      diagnostics_callback_group_);
  influence_timer_ = create_wall_timer(
      diagnostics_period, [this]() { PublishInfluences(); },
      diagnostics_callback_group_);
  marker_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      params_.interfaces.debug_marker_topic, rclcpp::QoS(1).reliable());
  if (params_.diagnostics.debug_marker_rate > 0.0) {
    marker_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / params_.diagnostics.debug_marker_rate),
        [this]() { PublishMarkers(); }, diagnostics_callback_group_);
  }
}

void IntelPegNode::InitializeAttachmentState(
    const ChainDescription &description) {
  // Attachment evaluation owns its own copy of the model.
  attachment_model_ = description;
  std::vector<int> attachment_geometry_indices;
  attachment_geometry_indices.reserve(attached_geometry_.size());
  for (const auto &attachment : attached_geometry_) {
    attachment_geometry_indices.push_back(static_cast<int>(attachment.second));
  }
  attachment_pose_cache_ =
      intel_peg::AttachmentPoseCache(std::move(attachment_geometry_indices));
  attachment_state_valid_ = attached_geometry_.empty();
  attachment_state_message_ = attachment_state_valid_
                                  ? "no attachment paths"
                                  : "waiting for attachment state evaluation";
}

} // namespace policy_execution_guardrails

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<policy_execution_guardrails::IntelPegNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                      4, false);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("intel_peg_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
