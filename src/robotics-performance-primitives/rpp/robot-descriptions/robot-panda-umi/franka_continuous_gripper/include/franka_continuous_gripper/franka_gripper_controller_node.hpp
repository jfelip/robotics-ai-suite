// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <franka_continuous_gripper_msgs/msg/gripper_state.hpp>
#include <franka_msgs/action/homing.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "franka_continuous_gripper/gripper_backend.hpp"
#include "franka_continuous_gripper/gripper_command_worker.hpp"
#include "franka_continuous_gripper/velocity_estimator.hpp"

namespace franka_continuous_gripper {

class FrankaGripperControllerNode : public rclcpp::Node {
 public:
  explicit FrankaGripperControllerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~FrankaGripperControllerNode() override;

 private:
  using Homing = franka_msgs::action::Homing;
  using GoalHandleHoming = rclcpp_action::ServerGoalHandle<Homing>;

  struct PublishedState {
    GripperBackendState backend;
    double velocity{0.0};
    bool valid{false};
  };

  GripperCommandWorkerConfig readWorkerConfig(double max_width);
  void validateParameters(double state_rate, double velocity_filter_alpha) const;
  void startStatePolling(double state_rate, double velocity_filter_alpha);
  void pollState(double state_rate, double velocity_filter_alpha);
  bool isPlausibleState(const GripperBackendState& state) const;
  void publishState();
  void stopService(const std::shared_ptr<std_srvs::srv::Trigger::Response>& response);
  rclcpp_action::GoalResponse handleHomingGoal(const rclcpp_action::GoalUUID&,
                                               std::shared_ptr<const Homing::Goal>);
  rclcpp_action::CancelResponse handleHomingCancel(
      const std::shared_ptr<GoalHandleHoming>& goal_handle);
  void handleHomingAccepted(const std::shared_ptr<GoalHandleHoming>& goal_handle);
  void executeHoming(const std::shared_ptr<GoalHandleHoming>& goal_handle);
  void logRejectedCommand(const char* command_name);

  std::shared_ptr<GripperBackend> backend_;
  std::unique_ptr<GripperCommandWorker> worker_;
  std::vector<std::string> joint_names_;

  double nominal_max_width_{0.08};
  int reconnect_after_failures_{10};
  std::chrono::duration<double> reconnect_backoff_{1.0};

  mutable std::mutex published_state_mutex_;
  PublishedState published_state_;
  std::mutex poll_mutex_;
  std::condition_variable poll_condition_;
  bool stop_polling_{false};
  std::thread state_poll_thread_;

  std::mutex homing_mutex_;
  std::thread homing_thread_;
  std::atomic<bool> homing_active_{false};
  std::string last_logged_worker_error_;

  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr position_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr velocity_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr effort_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  rclcpp_action::Server<Homing>::SharedPtr homing_server_;
  rclcpp::Publisher<franka_continuous_gripper_msgs::msg::GripperState>::SharedPtr state_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_publisher_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace franka_continuous_gripper