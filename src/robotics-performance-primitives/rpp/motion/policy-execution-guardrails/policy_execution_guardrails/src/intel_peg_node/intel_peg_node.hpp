// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <sched.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <policy_execution_guardrails_msgs/msg/constraint_influence_array.hpp>
#include <policy_execution_guardrails_msgs/srv/add_collision_constraint.hpp>
#include <policy_execution_guardrails_msgs/srv/remove_collision_constraint.hpp>
#include <policy_execution_guardrails_msgs/srv/update_collision_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "policy_execution_guardrails/intel_peg/attachment_state.hpp"
#include "policy_execution_guardrails/intel_peg/collision_source_model.hpp"
#include "policy_execution_guardrails/intel_peg/double_buffered_esdf.hpp"
#include "policy_execution_guardrails/intel_peg/peg_controller.hpp"
#include "policy_execution_guardrails/intel_peg/urdf_collision_model.hpp"

#include "node_parameters.hpp"

namespace policy_execution_guardrails {

// ROS 2 front end of the Intel PEG solver. A dedicated thread runs the control
// loop at `rate`; ROS callbacks only exchange state with it under mutexes.
class IntelPegNode : public rclcpp::Node {
public:
  IntelPegNode();
  ~IntelPegNode() override;

private:
  using AddCollisionConstraint =
      policy_execution_guardrails_msgs::srv::AddCollisionConstraint;
  using RemoveCollisionConstraint =
      policy_execution_guardrails_msgs::srv::RemoveCollisionConstraint;
  using UpdateCollisionPose =
      policy_execution_guardrails_msgs::srv::UpdateCollisionPose;
  using SetBool = std_srvs::srv::SetBool;
  using SteadyTimePoint = std::chrono::steady_clock::time_point;
  using DiagnosticValues = std::vector<diagnostic_msgs::msg::KeyValue>;

  static constexpr double kStatsWindowSec = 1.0;

  // Inputs captured once per control tick and kept immutable for the tick,
  // except for the twist, which a joint-velocity solve replaces.
  struct ControlTick {
    Eigen::VectorXd q;
    Eigen::VectorXd q_dot;
    Eigen::VectorXd twist;
    Eigen::VectorXd joint_velocity;
    intel_peg::AttachmentStateSnapshot attachment_snapshot;
    double steady_now_sec{0.0};
    bool command_is_fresh{false};
    bool deactivation_ramp_active{false};
    bool source_changed{false};
    CommandSource active_source{CommandSource::kNone};
    std::uint64_t source_generation{0u};
  };

  struct TraceSample {
    double timestamp_sec{0.0};
    std::string configured_input_mode;
    std::string active_source;
    std::uint64_t source_generation{0u};
    Eigen::VectorXd q;
    Eigen::VectorXd q_dot;
    Eigen::VectorXd requested_joint_velocity;
    Eigen::VectorXd twist;
    Eigen::VectorXd nominal_velocity;
    Eigen::VectorXd velocity;
  };

  struct DiagnosticsSnapshot {
    intel_peg::PegSolveResult result;
    double solve_duration_ms{0.0};
    bool active{false};
    bool has_joint_state{false};
    bool has_twist{false};
    bool has_joint_velocity{false};
    bool has_result{false};
    bool attachment_state_valid{false};
    std::uint64_t attachment_snapshot_generation{0u};
    std::uint64_t attachment_evaluated_generation{0u};
    double attachment_state_remaining_sec{0.0};
    bool has_motion_output{false};
    std::string attachment_state_message;
    CommandSource active_source{CommandSource::kNone};
    std::uint64_t source_transition_count{0u};
  };

  struct CollisionModelCounts {
    int robot_geometries{0};
    int static_obstacles{0};
    int environment_pairs{0};
    int self_pairs{0};
  };

  struct FrequencyStats {
    double mean_hz{0.0};
    double std_hz{0.0};
    double p99_hz{0.0};
    std::size_t window{0};
  };

  struct MetricStats {
    double mean{0.0};
    double std{0.0};
    double p99{0.0};
    std::size_t window{0};
  };

  // Rates and solve time over the last kStatsWindowSec, computed once per
  // diagnostics publish for the topic and the printed metrics.
  struct RuntimeStatistics {
    FrequencyStats joint_state;
    FrequencyStats twist;
    FrequencyStats joint_velocity;
    FrequencyStats esdf;
    FrequencyStats control;
    FrequencyStats output;
    MetricStats solve_duration;
  };

  // Construction (intel_peg_node.cpp).
  void LoadRobotModel(intel_peg::ChainDescription *description);
  void RegisterCollisionGeometry(
      const intel_peg::ChainDescription &description);
  void RegisterStaticObstacle(
      const intel_peg::CollisionGeometryDescription &geometry,
      int obstacle_geometry_index, int source_index);
  void RegisterRobotGeometry(
      const intel_peg::CollisionGeometryDescription &geometry,
      std::size_t description_index, int robot_geometry_index,
      int source_index);
  std::vector<int> ResolveSourceLinks(const std::vector<std::string> &names,
                                      const char *parameter_name) const;
  void ConfigureCollisionFilters();
  void CreateController(const intel_peg::ChainDescription &description);
  void CreateRosInterfaces();
  void CreateCallbackGroups();
  void CreateEsdfSubscription();
  void CreateCollisionServices();
  void CreateActivationServices();
  void CreateStateInterfaces();
  void CreateInputSubscriptions();
  void CreateDiagnosticsInterfaces();
  void InitializeAttachmentState(
      const intel_peg::ChainDescription &description);

  // Input callbacks and services (intel_peg_node/input_handlers.cpp).
  void OnJointState(const sensor_msgs::msg::JointState &message);
  bool ReadControlledJointState(
      const intel_peg::AttachmentJointState &positions,
      const std::unordered_map<std::string, double> &velocities,
      Eigen::VectorXd &q, Eigen::VectorXd &q_dot,
      double &oldest_time_sec) const;
  void OnTwist(const geometry_msgs::msg::TwistStamped &message);
  void OnJointVelocity(const std_msgs::msg::Float64MultiArray &message);
  void OnEsdfProduct(const tsdf_esdf_msgs::msg::EsdfProduct &product);
  bool UpdateEsdfTransform(const std::string &esdf_frame);
  void OnActivationRequest(const SetBool::Request &request,
                           SetBool::Response &response);
  void OnEsdfEnableRequest(const SetBool::Request &request,
                           SetBool::Response &response);
  std::string DescribeAttachmentStateError(
      const intel_peg::CollisionGeometryDescription &geometry,
      const intel_peg::AttachmentJointState &samples, double now_sec,
      const std::string &error) const;

  // Runtime collision obstacles (intel_peg_node/collision_services.cpp).
  void AddCollision(const AddCollisionConstraint::Request &request,
                    AddCollisionConstraint::Response &response);
  void RemoveCollision(const RemoveCollisionConstraint::Request &request,
                       RemoveCollisionConstraint::Response &response);
  void UpdateCollisionPoseByName(const UpdateCollisionPose::Request &request,
                                 UpdateCollisionPose::Response &response);
  int FindObstacleIndex(const std::string &name) const;

  // Threads and the control loop (intel_peg_node/control_loop.cpp).
  static bool ParseCpuList(const std::string &spec, cpu_set_t *cpus);
  void ApplyExecutorThreadAffinity();
  void ControlLoop();
  void ApplyControlThreadAffinity();
  void ApplyControlThreadScheduling();
  void ApplyBackgroundThreadAffinity();
  void Update();
  void CaptureControlInputs(ControlTick *tick);
  CommandSource SelectCommandSource(SteadyTimePoint now) const;
  std::uint64_t CommandGeneration(CommandSource source) const;
  void EvaluateAttachmentState(ControlTick *tick);
  bool PublishAttachmentState(bool valid, const std::string &message,
                              ControlTick *tick);
  void SolveCommand(ControlTick *tick, Eigen::VectorXd *velocity,
                    intel_peg::PegSolveResult *result);
  bool AdvanceTracePhase();
  void SolveWithCollisionModel(ControlTick *tick,
                               intel_peg::PegSolveResult *result);
  void HandleSafetyFault(const intel_peg::PegSolveResult &result,
                         Eigen::VectorXd *velocity);
  void ClearSafetyFault(const Eigen::VectorXd &velocity);
  double RecoveryEscapeScale(double recovery_elapsed_sec) const;
  Eigen::VectorXd LimitRecoveryCommand(const Eigen::VectorXd &target);
  void DeactivateOnUnrecoverableFault(const intel_peg::PegSolveResult &result);
  void PublishCommand(bool command_is_fresh, const Eigen::VectorXd &velocity);
  void RecordControlResult(SteadyTimePoint start, bool command_is_fresh,
                           const intel_peg::PegSolveResult &result);
  void StartDeactivationRamp();
  void UpdateDeactivationRamp();

  // Trajectory trace (intel_peg_node/trace.cpp).
  static std::string MakeTracePath();
  void TraceLoop();
  void EnqueueTrace(const ControlTick &tick,
                    const Eigen::VectorXd &nominal_velocity,
                    const Eigen::VectorXd &velocity);

  // Status, diagnostics and visualization (intel_peg_node/diagnostics.cpp).
  void PublishState();
  void PublishDiagnostics();
  DiagnosticsSnapshot CaptureDiagnosticsSnapshot();
  CollisionModelCounts ReadCollisionModelCounts();
  void AppendInputValues(const DiagnosticsSnapshot &snapshot,
                         DiagnosticValues *values) const;
  void AppendSolverValues(const DiagnosticsSnapshot &snapshot,
                          DiagnosticValues *values) const;
  void AppendEsdfValues(DiagnosticValues *values) const;
  void AppendRecoveryValues(const intel_peg::PegSolveResult &result,
                            DiagnosticValues *values) const;
  void AppendCollisionRowValues(const intel_peg::PegSolveResult &result,
                                DiagnosticValues *values) const;
  RuntimeStatistics ComputeRuntimeStatistics();
  void AppendRuntimeStatisticsValues(const RuntimeStatistics &stats,
                                     DiagnosticValues *values) const;
  void PrintRuntimeMetrics(const DiagnosticsSnapshot &snapshot,
                           const CollisionModelCounts &counts,
                           const RuntimeStatistics &stats);
  void RecordFrequencySample(std::deque<SteadyTimePoint> *samples);
  FrequencyStats ComputeFrequencyStats(
      const std::deque<SteadyTimePoint> &samples);
  void RecordDurationSample(double duration_ms);
  MetricStats ComputeMetricStats(
      const std::deque<std::pair<SteadyTimePoint, double>> &samples);
  void SnapshotCollisionRows(intel_peg::FclCollisionRows *rows,
                             std::vector<std::string> *obstacle_names);
  void PublishInfluences();
  void PublishMarkers();

  const NodeParameters params_;
  const double control_rate_;

  // Robot and collision model; immutable after construction unless noted.
  std::vector<std::string> joint_names_;
  std::unique_ptr<intel_peg::KinematicChain> chain_;
  // Protected by collision_mutex_.
  intel_peg::PrimitiveFclCollisionChecker collision_checker_;
  // Built once before geometry registration.
  std::vector<intel_peg::CollisionSourceLink> source_links_;
  std::unique_ptr<intel_peg::PegController> controller_;
  std::shared_ptr<intel_peg::DoubleBufferedEsdf> esdf_buffer_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  intel_peg::ChainDescription attachment_model_;
  // (robot geometry index, attachment_model_ geometry index) pairs.
  std::vector<std::pair<int, std::size_t>> attached_geometry_;
  // Control-thread-owned.
  intel_peg::AttachmentPoseCache attachment_pose_cache_;
  std::mutex collision_mutex_;
  // Protected by collision_mutex_.
  std::vector<std::string> obstacle_names_;

  // Input and published state; protected by state_mutex_.
  std::mutex state_mutex_;
  // Scratch outputs of the joint-state validity check.
  Eigen::VectorXd q_;
  Eigen::VectorXd q_dot_;
  Eigen::VectorXd joint_velocity_command_;
  Eigen::VectorXd twist_;
  intel_peg::AttachmentJointState joint_position_samples_;
  std::unordered_map<std::string, double> joint_velocity_samples_;
  std::uint64_t joint_position_generation_{0};
  std::uint64_t attachment_snapshot_generation_{0};
  std::uint64_t attachment_evaluated_generation_{0};
  double attachment_state_remaining_sec_{0.0};
  bool attachment_state_valid_{false};
  std::string attachment_state_message_;
  bool has_motion_output_{false};
  CommandSource active_command_source_{CommandSource::kNone};
  std::uint64_t source_transition_count_{0u};
  std::uint64_t twist_generation_{0u};
  std::uint64_t joint_velocity_generation_{0u};
  SteadyTimePoint last_twist_time_;
  SteadyTimePoint last_joint_velocity_time_;
  bool has_joint_state_{false};
  bool has_twist_{false};
  bool has_joint_velocity_{false};
  bool active_{true};
  bool deactivation_ramp_active_{false};
  Eigen::VectorXd last_output_velocity_;
  Eigen::VectorXd deactivation_ramp_initial_velocity_;
  SteadyTimePoint deactivation_ramp_start_{};
  intel_peg::FclCollisionRows last_rows_;
  intel_peg::PegSolveResult last_result_;
  double last_solve_duration_ms_{0.0};
  bool has_result_{false};

  // Control-thread state.
  bool recovery_active_{false};
  SteadyTimePoint recovery_start_time_{};
  Eigen::VectorXd last_valid_velocity_;
  double output_phase_{1.0};
  double trace_phase_{0.0};
  std::atomic<int> consecutive_safety_errors_{0};

  std::atomic<bool> enable_esdf_subscription_{true};
  std::atomic<std::uint64_t> esdf_products_accepted_{0u};
  std::atomic<std::uint64_t> esdf_products_rejected_for_validation_{0u};
  std::atomic<std::uint64_t> esdf_products_rejected_for_mask_{0};
  std::atomic<std::uint64_t> esdf_products_rejected_for_stale_{0};
  std::atomic<std::uint64_t> control_tick_count_{0};
  std::atomic<std::uint64_t> output_publish_count_{0};

  // Rate statistics; protected by metrics_mutex_.
  std::mutex metrics_mutex_;
  std::deque<SteadyTimePoint> control_tick_times_;
  std::deque<SteadyTimePoint> output_publish_times_;
  std::deque<SteadyTimePoint> joint_state_times_;
  std::deque<SteadyTimePoint> twist_times_;
  std::deque<SteadyTimePoint> joint_velocity_times_;
  std::deque<SteadyTimePoint> esdf_times_;
  std::deque<std::pair<SteadyTimePoint, double>> solve_duration_times_;

  int last_marker_count_{0};

  std::string trace_path_;
  std::deque<TraceSample> trace_queue_;
  std::mutex trace_mutex_;
  std::condition_variable trace_condition_;
  bool stop_trace_thread_{false};
  std::thread trace_thread_;

  rclcpp::CallbackGroup::SharedPtr state_callback_group_;
  rclcpp::CallbackGroup::SharedPtr twist_callback_group_;
  rclcpp::CallbackGroup::SharedPtr joint_velocity_callback_group_;
  rclcpp::CallbackGroup::SharedPtr esdf_callback_group_;
  rclcpp::CallbackGroup::SharedPtr diagnostics_callback_group_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr state_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostics_publisher_;
  rclcpp::Publisher<
      policy_execution_guardrails_msgs::msg::ConstraintInfluenceArray>::SharedPtr
      influence_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      marker_publisher_;
  rclcpp::Service<AddCollisionConstraint>::SharedPtr add_collision_service_;
  rclcpp::Service<RemoveCollisionConstraint>::SharedPtr
      remove_collision_service_;
  rclcpp::Service<UpdateCollisionPose>::SharedPtr
      update_collision_pose_service_;
  rclcpp::Service<SetBool>::SharedPtr activate_service_;
  rclcpp::Service<SetBool>::SharedPtr esdf_enable_service_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
      joint_state_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
      attachment_joint_state_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr
      twist_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr
      joint_velocity_subscription_;
  rclcpp::Subscription<tsdf_esdf_msgs::msg::EsdfProduct>::SharedPtr
      esdf_subscription_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr influence_timer_;
  rclcpp::TimerBase::SharedPtr marker_timer_;

  std::atomic<bool> stop_control_thread_{false};
  std::thread control_thread_;
};

} // namespace policy_execution_guardrails
