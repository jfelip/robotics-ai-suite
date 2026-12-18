// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TOPIC_BASED_HARDWARE_INTERFACE_HPP_
#define TOPIC_BASED_HARDWARE_INTERFACE_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#if __has_include(<hardware_interface/visibility_control.h>)
#include <hardware_interface/visibility_control.h>
#endif
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>


using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace physics_sim {

class TopicBasedHardwareInterface : public hardware_interface::SystemInterface {
 public:
  TopicBasedHardwareInterface(){};
  TopicBasedHardwareInterface(const TopicBasedHardwareInterface&) = delete;
  TopicBasedHardwareInterface& operator=(const TopicBasedHardwareInterface& other) = delete;
  TopicBasedHardwareInterface& operator=(TopicBasedHardwareInterface&& other) = delete;
  TopicBasedHardwareInterface(TopicBasedHardwareInterface&& other) = delete;
  ~TopicBasedHardwareInterface() override = default;

  hardware_interface::return_type prepare_command_mode_switch(
      const std::vector<std::string>& start_interfaces,
      const std::vector<std::string>& stop_interfaces) override;

  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string>& start_interfaces,
      const std::vector<std::string>& stop_interfaces) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;

  hardware_interface::return_type write(const rclcpp::Time& time,
                                        const rclcpp::Duration& period) override;

  CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;

  // Hardware lifecycle callbacks
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State& previous_state) override;


 private:
    void joint_state_cb(const sensor_msgs::msg::JointState::SharedPtr msg);
    void wrench_cb(const std::string& sensor_name,
             const geometry_msgs::msg::WrenchStamped::SharedPtr msg);
  struct InterfaceInfo {
    std::string interface_type;
    size_t size;
    bool& claim_flag;
  };

  // ROS2 node and pub/sub interfaces
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  std::unordered_map<std::string,
                     rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr>
      wrench_subscriptions_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pos_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr vel_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr eff_cmd_pub_;

    sensor_msgs::msg::JointState joint_state_msg_;
      std::mutex joint_state_mutex_;
      std::chrono::steady_clock::time_point last_joint_state_time_;
      bool received_joint_state_{false};
      bool initial_state_wait_logged_{false};
      double state_timeout_sec_{0.5};
      std::map<std::string, std::array<double, 6>> sensor_values_;
      std::map<std::string, std::array<double, 6>> sensor_state_values_;
      std::map<std::string, std::chrono::steady_clock::time_point> sensor_times_;
      std::mutex sensor_mutex_;

    hardware_interface::HardwareInfo info_;
    std::vector<double> hw_positions_;
    std::vector<double> hw_velocities_;
    std::vector<double> hw_efforts_;
    std::vector<double> hw_effort_commands_;
    std::vector<double> hw_velocity_commands_;
    std::vector<double> hw_position_commands_;
    std_msgs::msg::Float64MultiArray cmd_msg_;
    std::string command_mode_ = hardware_interface::HW_IF_VELOCITY;

  const std::vector<InterfaceInfo> command_interfaces_info_;
  rclcpp::Logger getLogger() const;
};
}  // namespace

#endif  // TOPIC_BASED_HARDWARE_INTERFACE_HPP_
