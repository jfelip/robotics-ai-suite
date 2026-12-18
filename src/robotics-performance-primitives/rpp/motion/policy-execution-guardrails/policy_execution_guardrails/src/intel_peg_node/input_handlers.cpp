// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <tf2/time.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <exception>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "intel_peg_node.hpp"
#include "node_utils.hpp"

namespace policy_execution_guardrails {
namespace {

// Returns nullptr for a usable sample, otherwise the reason it is rejected.
const char *JointSampleError(const sensor_msgs::msg::JointState &message,
                             const std::size_t index,
                             const std::size_t name_count,
                             const bool controlled, const double velocity) {
  if (name_count != 1) {
    return "duplicate joint name";
  }
  if (index >= message.position.size()) {
    return "missing position";
  }
  if (!std::isfinite(message.position[index])) {
    return "nonfinite position";
  }
  if (controlled && !std::isfinite(velocity)) {
    return "nonfinite velocity";
  }
  return nullptr;
}

} // namespace

void IntelPegNode::OnJointState(const sensor_msgs::msg::JointState &message) {
  std::unordered_map<std::string, std::size_t> name_counts;
  for (const auto &name : message.name) {
    ++name_counts[name];
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const double received_time_sec =
        SteadySeconds(std::chrono::steady_clock::now());
    for (std::size_t index = 0; index < message.name.size(); ++index) {
      const auto &name = message.name[index];
      const bool controlled =
          std::find(joint_names_.begin(), joint_names_.end(), name) !=
          joint_names_.end();
      const bool relevant =
          controlled ||
          attachment_model_.attachment_joint_models.count(name) != 0;
      const double velocity =
          index < message.velocity.size() ? message.velocity[index] : 0.0;
      const char *error = JointSampleError(message, index, name_counts.at(name),
                                           controlled, velocity);
      // A malformed named sample must replace, not retain, its old value.
      // Untouched names retain both their samples and receive timestamps.
      joint_position_samples_[name] = intel_peg::TimedJointPosition{
          error ? std::numeric_limits<double>::quiet_NaN()
                : message.position[index],
          received_time_sec};
      joint_velocity_samples_[name] = velocity;
      if (error && relevant) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                              "Invalid joint state for '%s' on '%s': %s",
                              name.c_str(),
                              params_.interfaces.joint_state_topic.c_str(),
                              error);
      }
    }
    double oldest_time_sec = 0.0;
    has_joint_state_ = ReadControlledJointState(
        joint_position_samples_, joint_velocity_samples_, q_, q_dot_,
        oldest_time_sec);
    ++joint_position_generation_;
  }
  RecordFrequencySample(&joint_state_times_);
}

bool IntelPegNode::ReadControlledJointState(
    const intel_peg::AttachmentJointState &positions,
    const std::unordered_map<std::string, double> &velocities,
    Eigen::VectorXd &q, Eigen::VectorXd &q_dot,
    double &oldest_time_sec) const {
  q = Eigen::VectorXd::Constant(joint_names_.size(),
                                std::numeric_limits<double>::quiet_NaN());
  q_dot = Eigen::VectorXd::Zero(joint_names_.size());
  oldest_time_sec = std::numeric_limits<double>::infinity();
  bool valid = !joint_names_.empty();
  for (std::size_t joint_index = 0; joint_index < joint_names_.size();
       ++joint_index) {
    const auto &name = joint_names_[joint_index];
    const auto position = positions.find(name);
    const auto velocity = velocities.find(name);
    const auto index = static_cast<Eigen::Index>(joint_index);
    if (velocity != velocities.end()) {
      q_dot[index] = velocity->second;
    }
    if (position == positions.end()) {
      valid = false;
      continue;
    }
    q[index] = position->second.position;
    const double received = position->second.received_time_sec;
    if (!std::isfinite(received) || received <= 0.0) {
      valid = false;
    } else {
      oldest_time_sec = std::min(oldest_time_sec, received);
    }
  }
  if (!std::isfinite(oldest_time_sec)) {
    oldest_time_sec = 0.0;
  }
  return valid && q.allFinite() && q_dot.allFinite();
}

void IntelPegNode::OnTwist(const geometry_msgs::msg::TwistStamped &message) {
  Eigen::VectorXd twist(6);
  twist << message.twist.linear.x, message.twist.linear.y,
      message.twist.linear.z, message.twist.angular.x,
      message.twist.angular.y, message.twist.angular.z;
  std::lock_guard<std::mutex> lock(state_mutex_);
  twist_ = std::move(twist);
  last_twist_time_ = std::chrono::steady_clock::now();
  has_twist_ = true;
  ++twist_generation_;
  RecordFrequencySample(&twist_times_);
}

void IntelPegNode::OnJointVelocity(
    const std_msgs::msg::Float64MultiArray &message) {
  if (message.data.size() != joint_names_.size()) {
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring joint velocity command with %zu values; expected %zu",
        message.data.size(), joint_names_.size());
    return;
  }
  Eigen::VectorXd command(joint_names_.size());
  for (std::size_t index = 0; index < message.data.size(); ++index) {
    if (!std::isfinite(message.data[index])) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Ignoring non-finite joint velocity command at index %zu", index);
      return;
    }
    command[static_cast<Eigen::Index>(index)] = message.data[index];
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  joint_velocity_command_ = std::move(command);
  last_joint_velocity_time_ = std::chrono::steady_clock::now();
  has_joint_velocity_ = true;
  ++joint_velocity_generation_;
  RecordFrequencySample(&joint_velocity_times_);
}

void IntelPegNode::OnEsdfProduct(
    const tsdf_esdf_msgs::msg::EsdfProduct &product) {
  if (!enable_esdf_subscription_.load()) {
    return;
  }
  RecordFrequencySample(&esdf_times_);
  const EsdfParameters &esdf = params_.esdf;
  if (!esdf.frame_id.empty() && product.grid.frame_id != esdf.frame_id) {
    return;
  }
  if (esdf.require_mask_applied &&
      (!product.mask_applied || !product.provenance.mask_applied)) {
    ++esdf_products_rejected_for_mask_;
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Rejected ESDF product sequence=%lu without an applied robot mask",
        static_cast<unsigned long>(product.product_sequence));
    return;
  }
  const rclcpp::Time product_time(product.product_stamp);
  if (product_time.nanoseconds() > 0 &&
      (now() - product_time).seconds() > esdf.stale_timeout_sec) {
    ++esdf_products_rejected_for_stale_;
    return;
  }
  if (product.grid.frame_id != params_.robot.base_frame &&
      !UpdateEsdfTransform(product.grid.frame_id)) {
    return;
  }
  std::string rejection_reason;
  if (!esdf_buffer_->Replace(product, &rejection_reason)) {
    ++esdf_products_rejected_for_validation_;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Rejected ESDF product sequence=%lu: %s",
                         static_cast<unsigned long>(product.product_sequence),
                         rejection_reason.c_str());
  } else {
    ++esdf_products_accepted_;
  }
}

// Stores the solver-base to ESDF-frame transform; false if TF is unavailable.
bool IntelPegNode::UpdateEsdfTransform(const std::string &esdf_frame) {
  try {
    const auto transform = tf_buffer_->lookupTransform(
        esdf_frame, params_.robot.base_frame, tf2::TimePointZero,
        tf2::durationFromSec(0.05));
    const auto &rotation = transform.transform.rotation;
    const double x = rotation.x;
    const double y = rotation.y;
    const double z = rotation.z;
    const double w = rotation.w;
    intel_peg::EsdfTransform esdf_transform;
    esdf_transform.rotation_solver_to_esdf <<
        1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
        2.0 * (x * z + y * w), 2.0 * (x * y + z * w),
        1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
        2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
        1.0 - 2.0 * (x * x + y * y);
    esdf_transform.translation_solver_to_esdf <<
        transform.transform.translation.x,
        transform.transform.translation.y,
        transform.transform.translation.z;
    esdf_buffer_->SetTransform(esdf_transform);
  } catch (const tf2::TransformException &) {
    return false;
  }
  return true;
}

void IntelPegNode::OnActivationRequest(const SetBool::Request &request,
                                       SetBool::Response &response) {
  RCLCPP_INFO(get_logger(), "Activation request received: data=%s",
              BoolString(request.data));
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (request.data) {
    if (!active_) {
      has_motion_output_ = false;
    }
    deactivation_ramp_active_ = false;
    active_ = true;
  } else if (active_ && !deactivation_ramp_active_) {
    StartDeactivationRamp();
  }
  consecutive_safety_errors_ = 0;
  recovery_active_ = false;
  recovery_start_time_ = SteadyTimePoint{};
  response.success = true;
  response.message = request.data ? "Intel PEG enabled"
                                  : "Intel PEG deactivation ramp started";
  RCLCPP_INFO(get_logger(),
              "Activation response sent: success=true, active=%s, message=%s",
              BoolString(active_ && !deactivation_ramp_active_),
              response.message.c_str());
}

void IntelPegNode::OnEsdfEnableRequest(const SetBool::Request &request,
                                       SetBool::Response &response) {
  // Serialize with both the solver and ESDF ingestion. A successful reply
  // acknowledges the applied solver configuration, not a queued parameter
  // write. No old Solve() can still be using the detached buffer after this
  // lock is acquired.
  std::lock_guard<std::mutex> lock(collision_mutex_);
  try {
    const auto mirrored = set_parameter(
        rclcpp::Parameter("enable_esdf_subscription", request.data));
    if (!mirrored.successful) {
      response.success = false;
      response.message = "ESDF request rejected: " + mirrored.reason;
      return;
    }
    controller_->SetEsdfBuffer(request.data ? esdf_buffer_ : nullptr);
    controller_->ResetCollisionCache();
    enable_esdf_subscription_.store(request.data);
    response.success = true;
    response.message =
        request.data
            ? "ESDF enabled in Diff-IK solver; fresh field readiness is separate"
            : "ESDF disabled in Diff-IK solver; buffer detached and collision "
              "cache cleared";
  } catch (const std::exception &error) {
    response.success = false;
    response.message = std::string("ESDF configuration failed: ") + error.what();
  }
}

std::string IntelPegNode::DescribeAttachmentStateError(
    const intel_peg::CollisionGeometryDescription &geometry,
    const intel_peg::AttachmentJointState &samples, const double now_sec,
    const std::string &error) const {
  const auto &joint_models = attachment_model_.attachment_joint_models;
  std::vector<std::string> dependencies = geometry.attachment_path;
  for (std::size_t index = 0; index < dependencies.size(); ++index) {
    const auto model = joint_models.find(dependencies[index]);
    if (model != joint_models.end() && !model->second.mimic_driver.empty() &&
        std::find(dependencies.begin(), dependencies.end(),
                  model->second.mimic_driver) == dependencies.end()) {
      dependencies.push_back(model->second.mimic_driver);
    }
  }
  std::ostringstream message;
  message << error << "; joint_state_topic='"
          << params_.interfaces.joint_state_topic << "', now_sec="
          << std::setprecision(17) << now_sec
          << ", timeout_sec=" << params_.control.joint_state_timeout
          << ", joint_ages_sec={";
  bool first = true;
  for (const auto &name : dependencies) {
    const auto model = joint_models.find(name);
    if (model != joint_models.end() &&
        model->second.joint_type ==
            static_cast<int>(intel_peg::JointType::kFixed)) {
      continue;
    }
    message << (first ? "" : ", ") << name << ": ";
    first = false;
    const auto sample = samples.find(name);
    if (sample == samples.end()) {
      message << "missing";
    } else {
      message << now_sec - sample->second.received_time_sec;
    }
  }
  message << '}';
  return message.str();
}

} // namespace policy_execution_guardrails
