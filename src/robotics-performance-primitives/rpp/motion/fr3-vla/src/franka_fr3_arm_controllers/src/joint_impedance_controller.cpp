// Copyright (c) 2025 Franka Robotics GmbH
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <franka_fr3_arm_controllers/joint_impedance_controller.hpp>

#include <Eigen/Eigen>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <exception>
#include <limits>
#include <string>

using std::placeholders::_1;

namespace franka_fr3_arm_controllers {

controller_interface::InterfaceConfiguration
JointImpedanceController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(namespace_prefix_ + arm_id_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration
JointImpedanceController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(namespace_prefix_ + arm_id_ + "_joint" + std::to_string(i) +
                           "/position");
    config.names.push_back(namespace_prefix_ + arm_id_ + "_joint" + std::to_string(i) +
                           "/velocity");
  }
  return config;
}

controller_interface::return_type JointImpedanceController::update(
    const rclcpp::Time& /*time*/,
  const rclcpp::Duration& period) {
  updateJointStates_();
  if (gello_position_values_valid_) {
    const double time_since_last_joint_state = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - last_joint_state_receipt_time_).count();
    if (time_since_last_joint_state >= 0.5) {
      gello_position_values_valid_ = false;
    }
  }
  Vector7d q_goal = q_;
  Vector7d tau_d_calculated;

  if (!motion_generator_initialized_) {
    // Keep torque control active while waiting for the first external target.
    if (!hold_position_initialized_) {
      hold_position_ = q_;
      hold_position_initialized_ = true;
    }
    motion_generator_initialized_ = initializeMotionGenerator_();

    if (!motion_generator_initialized_) {
      tau_d_calculated = calculateTauDGains_(hold_position_, period);
      writeTorqueCommands_(tau_d_calculated);
      return controller_interface::return_type::OK;
    }
  }

  if (!move_to_start_position_finished_) {
    // We have received valid joint states and initialized the motion generator
    // Now we move smoothly to the first joint position received from the input topic
    auto trajectory_time = this->get_node()->now() - start_time_;
    auto motion_generator_output = motion_generator_->getDesiredJointPositions(trajectory_time);
    move_to_start_position_finished_ = motion_generator_output.second;

    q_goal = motion_generator_output.first;
  }

  if (move_to_start_position_finished_) {
    if (!gello_position_values_valid_) {
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                           "No valid joint states received from Gello; holding last target");
      q_goal = hold_position_;
    } else {
      for (int i = 0; i < num_joints; ++i) {
        q_goal(i) = gello_position_values_[i];
      }
      hold_position_ = q_goal;
    }
  }

  tau_d_calculated = calculateTauDGains_(q_goal, period);

  writeTorqueCommands_(tau_d_calculated);

  return controller_interface::return_type::OK;
}

void JointImpedanceController::jointStateCallback_(const sensor_msgs::msg::JointState msg) {
  if (msg.position.size() < gello_position_values_.size()) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Received joint state size is smaller than expected size.");
    return;
  }

  std::copy(msg.position.begin(), msg.position.begin() + gello_position_values_.size(),
            gello_position_values_.begin());

  last_joint_state_time_ = get_node()->now();
  last_joint_state_receipt_time_ = std::chrono::steady_clock::now();
  validateGelloPositions_(msg);
}

CallbackReturn JointImpedanceController::on_init() {
  try {
    auto_declare<std::string>("arm_id", "");
    auto_declare<std::string>("gello_topic", "gello/joint_states");
    auto_declare<std::vector<double>>("k_gains", {});
    auto_declare<std::vector<double>>("d_gains", {});
    auto_declare<std::vector<double>>(
      "effort_limits", {20.0, 20.0, 20.0, 20.0, 8.0, 8.0, 8.0});
    auto_declare<std::vector<double>>(
      "effort_rate_limits", {100.0, 100.0, 100.0, 100.0, 30.0, 20.0, 15.0});
    auto_declare<double>("k_alpha", 0.99);
  } catch (const std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn JointImpedanceController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  arm_id_ = get_node()->get_parameter("arm_id").as_string();
  gello_topic_ = get_node()->get_parameter("gello_topic").as_string();
  namespace_prefix_ = get_node()->get_namespace();
  if (namespace_prefix_ == "/" || namespace_prefix_.empty()) {
    namespace_prefix_.clear();
  } else {
    // Remove leading slash and add trailing underscore
    namespace_prefix_ = namespace_prefix_.substr(1) + "_";
  }

  auto k_gains = get_node()->get_parameter("k_gains").as_double_array();
  auto d_gains = get_node()->get_parameter("d_gains").as_double_array();
  auto effort_limits = get_node()->get_parameter("effort_limits").as_double_array();
  auto effort_rate_limits = get_node()->get_parameter("effort_rate_limits").as_double_array();
  auto k_alpha = get_node()->get_parameter("k_alpha").as_double();

  if (!validateGains_(k_gains, "k_gains") || !validateGains_(d_gains, "d_gains") ||
      !validateGains_(effort_limits, "effort_limits") ||
      !validateGains_(effort_rate_limits, "effort_rate_limits")) {
    return CallbackReturn::FAILURE;
  }

  for (int i = 0; i < num_joints; ++i) {
    d_gains_(i) = d_gains.at(i);
    k_gains_(i) = k_gains.at(i);
    if (effort_limits.at(i) <= 0.0) {
      RCLCPP_FATAL(get_node()->get_logger(), "effort_limits must be positive");
      return CallbackReturn::FAILURE;
    }
    if (effort_rate_limits.at(i) <= 0.0) {
      RCLCPP_FATAL(get_node()->get_logger(), "effort_rate_limits must be positive");
      return CallbackReturn::FAILURE;
    }
    effort_limits_(i) = effort_limits.at(i);
    effort_rate_limits_(i) = effort_rate_limits.at(i);
  }

  if (k_alpha < 0.0 || k_alpha > 1.0) {
    RCLCPP_FATAL(get_node()->get_logger(), "k_alpha should be in the range [0, 1]");
    return CallbackReturn::FAILURE;
  }

  k_alpha_ = k_alpha;

  dq_filtered_.setZero();

  auto parameters_client =
      std::make_shared<rclcpp::AsyncParametersClient>(get_node(), "robot_state_publisher");
  parameters_client->wait_for_service();

  auto future = parameters_client->get_parameters({"robot_description"});
  auto result = future.get();
  if (!result.empty()) {
    robot_description_ = result[0].value_to_string();
  } else {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to get robot_description parameter.");
  }

  joint_state_subscriber_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
      gello_topic_, 1,
      [this](const sensor_msgs::msg::JointState& msg) { jointStateCallback_(msg); });

  return CallbackReturn::SUCCESS;
}

CallbackReturn JointImpedanceController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  // Hold the pose at activation until the first valid leader target arrives.
  updateJointStates_();
  hold_position_ = q_;
  hold_position_initialized_ = true;
  motion_generator_initialized_ = false;
  move_to_start_position_finished_ = false;
  gello_position_values_valid_ = false;
  effort_initialized_ = false;
  motion_generator_.reset();
  last_joint_state_time_ = get_node()->now();
  dq_filtered_.setZero();
  start_time_ = this->get_node()->now();

  return CallbackReturn::SUCCESS;
}

auto JointImpedanceController::calculateTauDGains_(
  const Vector7d& q_goal, const rclcpp::Duration& period) -> Vector7d {
  dq_filtered_ = (1 - k_alpha_) * dq_filtered_ + k_alpha_ * dq_;
  Vector7d tau_d_calculated;
  tau_d_calculated = k_gains_.cwiseProduct(q_goal - q_) + d_gains_.cwiseProduct(-dq_filtered_);
  for (int i = 0; i < num_joints; ++i) {
    tau_d_calculated(i) = std::clamp(
        tau_d_calculated(i), -effort_limits_(i), effort_limits_(i));
    if (!effort_initialized_) {
      previous_effort_(i) = 0.0;
    }
    const double cycle_seconds = std::clamp(period.seconds(), 0.0005, 0.01);
    const double max_delta = effort_rate_limits_(i) * cycle_seconds;
    tau_d_calculated(i) = std::clamp(
        tau_d_calculated(i), previous_effort_(i) - max_delta, previous_effort_(i) + max_delta);
  }
  previous_effort_ = tau_d_calculated;
  effort_initialized_ = true;

  return tau_d_calculated;
}

bool JointImpedanceController::validateGains_(const std::vector<double>& gains,
                                              const std::string& gains_name) {
  if (gains.empty()) {
    RCLCPP_FATAL(get_node()->get_logger(), "%s parameter not set", gains_name.c_str());
    return false;
  }

  if (gains.size() != static_cast<uint>(num_joints)) {
    RCLCPP_FATAL(get_node()->get_logger(), "%s should be of size %d but is of size %ld",
                 gains_name.c_str(), num_joints, gains.size());
    return false;
  }

  return true;
}

void JointImpedanceController::validateGelloPositions_(const sensor_msgs::msg::JointState& msg) {
  (void)msg;
  const double max_time_diff = 0.5;
  const double time_since_last_joint_state = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_joint_state_receipt_time_).count();
  gello_position_values_valid_ =
      (time_since_last_joint_state >= 0.0 && time_since_last_joint_state < max_time_diff);
  if (!gello_position_values_valid_) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Gello position values are not valid. Time since last joint state: %f // Time "
                "stamp validation is disabled across clock domains",
                time_since_last_joint_state);
  }
}

void JointImpedanceController::updateJointStates_() {
  for (auto i = 0; i < num_joints; ++i) {
    const auto& position_interface = state_interfaces_.at(2 * i);
    const auto& velocity_interface = state_interfaces_.at(2 * i + 1);

    assert(position_interface.get_interface_name() == "position");
    assert(velocity_interface.get_interface_name() == "velocity");

    // A state that cannot be read this cycle is NaN, as the deprecated get_value() returned.
    q_(i) = position_interface.get_optional().value_or(std::numeric_limits<double>::quiet_NaN());
    dq_(i) = velocity_interface.get_optional().value_or(std::numeric_limits<double>::quiet_NaN());
  }
}

void JointImpedanceController::writeTorqueCommands_(const Vector7d& tau_d) {
  bool written = true;
  for (int i = 0; i < num_joints; ++i) {
    written = command_interfaces_[i].set_value(tau_d(i)) && written;
  }
  if (!written) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                         "Could not write every joint torque command this cycle");
  }
}

bool JointImpedanceController::initializeMotionGenerator_() {
  if (!gello_position_values_valid_) {
    // Only send a warning once every 10 seconds in order not to spam the log
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 10 * 1000,
                         "Waiting for valid joint states...");
    return false;
  }

  Vector7d q_goal;
  updateJointStates_();
  for (int i = 0; i < num_joints; ++i) {
    q_goal(i) = gello_position_values_[i];
  }
  RCLCPP_INFO(get_node()->get_logger(), "q_goal of motion generator: [%f, %f, %f, %f, %f, %f, %f]",
              q_goal(0), q_goal(1), q_goal(2), q_goal(3), q_goal(4), q_goal(5), q_goal(6));

  const double motion_generator_speed_factor = 0.05;
  motion_generator_ = std::make_unique<MotionGenerator>(motion_generator_speed_factor, q_, q_goal);
  return true;
}

}  // namespace franka_fr3_arm_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_fr3_arm_controllers::JointImpedanceController,
                       controller_interface::ControllerInterface)
