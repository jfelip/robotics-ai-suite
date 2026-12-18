// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "pluginlib/class_list_macros.hpp"
#include "physics_sim/topic_based_hardware_interface.hpp"

using namespace hardware_interface;

namespace physics_sim {

namespace {

std::string normalize_topic_name(std::string topic) {
  while (topic.size() > 1U && topic.rfind("//", 0U) == 0U) {
    topic.erase(0U, 1U);
  }
  return topic;
}

}  // namespace

void TopicBasedHardwareInterface::joint_state_cb(
    const sensor_msgs::msg::JointState::SharedPtr msg) {
  if (msg->name.size() != msg->position.size() ||
      msg->name.size() != msg->velocity.size() ||
      msg->name.size() != msg->effort.size()) {
    RCLCPP_WARN(getLogger(),
                "Ignoring malformed joint state: names=%zu positions=%zu velocities=%zu efforts=%zu",
                msg->name.size(), msg->position.size(), msg->velocity.size(), msg->effort.size());
    return;
  }

  std::lock_guard<std::mutex> lock(joint_state_mutex_);
  joint_state_msg_ = *msg;
  last_joint_state_time_ = std::chrono::steady_clock::now();
  if (!received_joint_state_ && initial_state_wait_logged_) {
    RCLCPP_INFO(getLogger(), "Simulator joint state received; hardware state is live");
  }
  received_joint_state_ = true;
}

void TopicBasedHardwareInterface::wrench_cb(
    const std::string& sensor_name,
    const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(sensor_mutex_);
  sensor_values_[sensor_name] = {
      msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z,
      msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z};
  sensor_times_[sensor_name] = std::chrono::steady_clock::now();
}

hardware_interface::return_type TopicBasedHardwareInterface::prepare_command_mode_switch(
    const std::vector<std::string>& start_interfaces,
    const std::vector<std::string>& stop_interfaces) {
  RCLCPP_INFO(getLogger(), "Preparing command mode switch. HW: %s (start=%zu, stop=%zu)", 
              info_.name.c_str(), start_interfaces.size(), stop_interfaces.size());
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type TopicBasedHardwareInterface::perform_command_mode_switch(
    const std::vector<std::string>& start_interfaces,
    const std::vector<std::string>& stop_interfaces) {
    
    // Filter interfaces to only those belonging to this hardware's joints
    std::vector<std::string> my_start_interfaces;
    for (const auto& interface : start_interfaces) {
        for (const auto& joint : info_.joints) {
            // Interface format is "joint_name/interface_type"
            if (interface.find(joint.name + "/") == 0) {
                my_start_interfaces.push_back(interface);
                break;
            }
        }
    }
    
    // Only process if there are interfaces for this hardware
    if (my_start_interfaces.empty()) {
        RCLCPP_DEBUG(getLogger(), "No interfaces to switch for HW: %s", info_.name.c_str());
        return hardware_interface::return_type::OK;
    }
    
    RCLCPP_INFO(getLogger(), "Performing command mode switch. HW: %s (%zu interfaces)", 
                info_.name.c_str(), my_start_interfaces.size());
    
    // Determine new mode from the first matching interface
    std::string new_mode;
    for (const auto& interface : my_start_interfaces) {
        if (interface.find(hardware_interface::HW_IF_POSITION) != std::string::npos) {
            new_mode = hardware_interface::HW_IF_POSITION;
            break;
        } else if (interface.find(hardware_interface::HW_IF_VELOCITY) != std::string::npos) {
            new_mode = hardware_interface::HW_IF_VELOCITY;
            break;
        } else if (interface.find(hardware_interface::HW_IF_EFFORT) != std::string::npos) {
            new_mode = hardware_interface::HW_IF_EFFORT;
            break;
        }
    }
    
    if (new_mode.empty()) {
        RCLCPP_WARN(getLogger(), "Could not determine new mode from interfaces");
        return hardware_interface::return_type::OK;
    }
    
    // Only switch if mode actually changed
    if (new_mode == command_mode_) {
        RCLCPP_DEBUG(getLogger(), "Mode unchanged: %s", command_mode_.c_str());
        return hardware_interface::return_type::OK;
    }
    
    // Perform the mode switch
    if (new_mode == hardware_interface::HW_IF_POSITION) {
        RCLCPP_INFO(getLogger(), "Switching to POSITION mode - initializing with current positions");
        for (size_t i = 0; i < hw_position_commands_.size(); i++) {
            hw_position_commands_[i] = hw_positions_[i];
        }
        command_mode_ = hardware_interface::HW_IF_POSITION;
    } else if (new_mode == hardware_interface::HW_IF_VELOCITY) {
        RCLCPP_INFO(getLogger(), "Switching to VELOCITY mode - initializing to zero");
        for (size_t i = 0; i < hw_velocity_commands_.size(); i++) {
            hw_velocity_commands_[i] = 0.0;
        }
        command_mode_ = hardware_interface::HW_IF_VELOCITY;
    } else if (new_mode == hardware_interface::HW_IF_EFFORT) {
        RCLCPP_INFO(getLogger(), "Switching to EFFORT mode - initializing to zero");
        for (size_t i = 0; i < hw_effort_commands_.size(); i++) {
            hw_effort_commands_[i] = 0.0;
        }
        command_mode_ = hardware_interface::HW_IF_EFFORT;
    }
    
    return hardware_interface::return_type::OK;
}

std::vector<hardware_interface::StateInterface> TopicBasedHardwareInterface::export_state_interfaces() {
  RCLCPP_INFO(getLogger(), "Exporting state interfaces: %s", info_.name.c_str());
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (auto i = 0U; i < info_.joints.size(); i++) {
    RCLCPP_INFO(getLogger(), "--| %02u: %s", i, info_.joints[i].name.c_str());
    state_interfaces.emplace_back(StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_.at(i)));
    RCLCPP_INFO(getLogger(), "----| %s", hardware_interface::HW_IF_POSITION);
    state_interfaces.emplace_back(StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_.at(i)));
    RCLCPP_INFO(getLogger(), "----| %s", hardware_interface::HW_IF_VELOCITY);
    state_interfaces.emplace_back(
        StateInterface(info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_efforts_.at(i)));
    RCLCPP_INFO(getLogger(), "----| %s", hardware_interface::HW_IF_EFFORT);
  }
  for (const auto& sensor : info_.sensors) {
    auto& values = sensor_state_values_.at(sensor.name);
    for (const auto& interface : sensor.state_interfaces) {
      const auto value_index =
          interface.name == "force.x" ? 0U : interface.name == "force.y" ? 1U :
          interface.name == "force.z" ? 2U : interface.name == "torque.x" ? 3U :
          interface.name == "torque.y" ? 4U : interface.name == "torque.z" ? 5U : 6U;
      if (value_index < values.size()) {
        state_interfaces.emplace_back(StateInterface(
            sensor.name, interface.name, &values[value_index]));
      }
    }
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> TopicBasedHardwareInterface::export_command_interfaces() {
  RCLCPP_INFO(getLogger(), "Exporting control interfaces: %s", info_.name.c_str());
  std::vector<hardware_interface::CommandInterface> command_interfaces;
    command_interfaces.reserve(info_.joints.size());
  for (auto i = 0U; i < info_.joints.size(); i++) {
    RCLCPP_INFO(getLogger(), "--| %02u: %s", i, info_.joints[i].name.c_str());
    command_interfaces.emplace_back(CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_position_commands_.at(i)));
    RCLCPP_INFO(getLogger(), "----| %s", hardware_interface::HW_IF_POSITION);
    command_interfaces.emplace_back(CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocity_commands_.at(i)));
    RCLCPP_INFO(getLogger(), "----| %s", hardware_interface::HW_IF_VELOCITY);
    command_interfaces.emplace_back(CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_effort_commands_.at(i)));
    RCLCPP_INFO(getLogger(), "----| %s", hardware_interface::HW_IF_EFFORT);
  }
  return command_interfaces;
}

CallbackReturn TopicBasedHardwareInterface::on_activate(const rclcpp_lifecycle::State& previous_state) {
  // Implementation logic for activating the hardware interface
    RCLCPP_INFO(getLogger(), "Activating hardware interface %s", info_.name.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn TopicBasedHardwareInterface::on_deactivate(const rclcpp_lifecycle::State& previous_state) {
  // Implementation logic for deactivating the hardware interface
  RCLCPP_INFO(getLogger(), "Deactivating hardware interface %s", info_.name.c_str());
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type TopicBasedHardwareInterface::read(const rclcpp::Time& time,
                                                                  const rclcpp::Duration& period) {
  rclcpp::spin_some(node_);

  std::lock_guard<std::mutex> lock(joint_state_mutex_);
  if (!received_joint_state_) {
    if (!initial_state_wait_logged_) {
      RCLCPP_INFO(getLogger(),
                  "Waiting for simulator joint state; retaining configured initial state");
      initial_state_wait_logged_ = true;
    }
    return hardware_interface::return_type::OK;
  }

  const auto age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_joint_state_time_).count();
  if (age > state_timeout_sec_) {
    RCLCPP_ERROR_THROTTLE(getLogger(), *node_->get_clock(), 1000,
                          "Simulator joint state is stale (age=%.3fs, timeout=%.3fs)",
                          age, state_timeout_sec_);
    return hardware_interface::return_type::ERROR;
  }

  for (auto i = 0U; i < info_.joints.size(); i++) {
    auto it = std::find(joint_state_msg_.name.begin(), joint_state_msg_.name.end(),
                        info_.joints[i].name);
    if (it == joint_state_msg_.name.end()) {
      RCLCPP_ERROR_THROTTLE(getLogger(), *node_->get_clock(), 1000,
                            "Simulator joint state is missing joint '%s'",
                            info_.joints[i].name.c_str());
      return hardware_interface::return_type::ERROR;
    }
    const auto idx = static_cast<size_t>(std::distance(joint_state_msg_.name.begin(), it));
    hw_positions_[i] = joint_state_msg_.position[idx];
    hw_velocities_[i] = joint_state_msg_.velocity[idx];
    hw_efforts_[i] = joint_state_msg_.effort[idx];
  }

  std::lock_guard<std::mutex> sensor_lock(sensor_mutex_);
  for (const auto& sensor : info_.sensors) {
    const auto time_it = sensor_times_.find(sensor.name);
    if (time_it == sensor_times_.end() ||
        std::chrono::duration<double>(std::chrono::steady_clock::now() - time_it->second).count() >
            state_timeout_sec_) {
      RCLCPP_WARN_THROTTLE(getLogger(), *node_->get_clock(), 5000,
                           "Simulator sensor state is missing or stale for '%s'; using zero wrench",
                           sensor.name.c_str());
      sensor_state_values_.at(sensor.name) = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
      continue;
    }
    for (const auto& interface : sensor.state_interfaces) {
      if (interface.name != "force.x" && interface.name != "force.y" &&
          interface.name != "force.z" && interface.name != "torque.x" &&
          interface.name != "torque.y" && interface.name != "torque.z") {
        RCLCPP_ERROR_THROTTLE(getLogger(), *node_->get_clock(), 1000,
                              "Unsupported sensor state interface '%s/%s'",
                              sensor.name.c_str(), interface.name.c_str());
        return hardware_interface::return_type::ERROR;
      }
    }
    sensor_state_values_.at(sensor.name) = sensor_values_.at(sensor.name);
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type TopicBasedHardwareInterface::write(const rclcpp::Time& time,
                                                                   const rclcpp::Duration& period) {
    // Publish the command values to the appropriate topic based on current command mode
    if (command_mode_ == hardware_interface::HW_IF_VELOCITY) {
        cmd_msg_.data = hw_velocity_commands_;
        vel_cmd_pub_->publish(cmd_msg_);
    } else if (command_mode_ == hardware_interface::HW_IF_EFFORT) {
        cmd_msg_.data = hw_effort_commands_;
        eff_cmd_pub_->publish(cmd_msg_);
    } else if (command_mode_ == hardware_interface::HW_IF_POSITION) {
        cmd_msg_.data = hw_position_commands_;
        pos_cmd_pub_->publish(cmd_msg_);
    } else {
        RCLCPP_ERROR(getLogger(), "Invalid command mode: %s", command_mode_.c_str());
        return hardware_interface::return_type::ERROR;
    }
    return hardware_interface::return_type::OK;
}

CallbackReturn TopicBasedHardwareInterface::on_init(const hardware_interface::HardwareInfo& info) {
  // Copy the hardware info early so getLogger() can use it
  info_ = info;
  
  // Implementation logic for initializing the hardware interface
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Log the hardware information
  RCLCPP_INFO(getLogger(), "Initializing hardware interface with the following info:");
  RCLCPP_INFO(getLogger(), "Name: %s", info.name.c_str());
  RCLCPP_INFO(getLogger(), "Type: %s", info.type.c_str());

  for (const auto& param : info.hardware_parameters) {
    RCLCPP_INFO(getLogger(), "Parameter: %s = %s", param.first.c_str(), param.second.c_str());
  }

  for (const auto& joint : info.joints) {
    RCLCPP_INFO(getLogger(), "Joint: %s", joint.name.c_str());
    for (const auto& param : joint.parameters) {
      RCLCPP_INFO(getLogger(), "  Parameter: %s = %s", param.first.c_str(), param.second.c_str());
    }
  }

  for (const auto& sensor : info.sensors) {
    RCLCPP_INFO(getLogger(), "Sensor: %s", sensor.name.c_str());
    for (const auto& param : sensor.parameters) {
      RCLCPP_INFO(getLogger(), "  Parameter: %s = %s", param.first.c_str(), param.second.c_str());
    }
  }

  for (const auto& gpio : info.gpios) {
    RCLCPP_INFO(getLogger(), "GPIO: %s", gpio.name.c_str());
    for (const auto& param : gpio.parameters) {
      RCLCPP_INFO(getLogger(), "  Parameter: %s = %s", param.first.c_str(), param.second.c_str());
    }
  }

  const auto get_parameter = [this](const std::string& name) -> std::string {
    const auto it = info_.hardware_parameters.find(name);
    if (it == info_.hardware_parameters.end() || it->second.empty()) {
      RCLCPP_ERROR(getLogger(), "Missing required hardware parameter '%s'", name.c_str());
      return {};
    }
    return it->second;
  };

  const std::string pos_cmd_topic = normalize_topic_name(get_parameter("joint_pos_cmd_topic"));
  const std::string vel_cmd_topic = normalize_topic_name(get_parameter("joint_vel_cmd_topic"));
  const std::string eff_cmd_topic = normalize_topic_name(get_parameter("joint_eff_cmd_topic"));
  const std::string joint_state_topic = normalize_topic_name(get_parameter("joint_state_topic"));
  if (pos_cmd_topic.empty() || vel_cmd_topic.empty() || eff_cmd_topic.empty() ||
      joint_state_topic.empty()) {
    return CallbackReturn::ERROR;
  }

  const auto timeout_it = info_.hardware_parameters.find("state_timeout_sec");
  if (timeout_it != info_.hardware_parameters.end()) {
    try {
      state_timeout_sec_ = std::stod(timeout_it->second);
    } catch (const std::exception&) {
      RCLCPP_ERROR(getLogger(), "Invalid state_timeout_sec '%s'", timeout_it->second.c_str());
      return CallbackReturn::ERROR;
    }
    if (state_timeout_sec_ <= 0.0) {
      RCLCPP_ERROR(getLogger(), "state_timeout_sec must be greater than zero");
      return CallbackReturn::ERROR;
    }
  }

  // Create the ROS2 node
  RCLCPP_INFO(getLogger(), "Creating ROS2 node");
  node_ = std::make_shared<rclcpp::Node>((info.name + "_hw_interface").c_str());

  // Create the ROS2 publishers - use SystemDefaultsQoS for compatibility with ros2_control
  pos_cmd_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(pos_cmd_topic, rclcpp::SystemDefaultsQoS());
  vel_cmd_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(vel_cmd_topic, rclcpp::SystemDefaultsQoS());
  eff_cmd_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(eff_cmd_topic, rclcpp::SystemDefaultsQoS());

  // Create the ROS2 subscribers
  joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    joint_state_topic,
    rclcpp::SystemDefaultsQoS(),
    std::bind(&TopicBasedHardwareInterface::joint_state_cb, this, std::placeholders::_1));

  for (const auto& sensor : info_.sensors) {
    const auto topic_it = sensor.parameters.find("wrench_topic");
    if (topic_it == sensor.parameters.end() || topic_it->second.empty()) {
      RCLCPP_ERROR(getLogger(), "Sensor '%s' is missing required 'wrench_topic' parameter",
                   sensor.name.c_str());
      return CallbackReturn::ERROR;
    }
    sensor_values_.emplace(sensor.name, std::array<double, 6>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
    sensor_state_values_.emplace(sensor.name, std::array<double, 6>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
    const auto wrench_topic = normalize_topic_name(topic_it->second);
    wrench_subscriptions_[sensor.name] = node_->create_subscription<geometry_msgs::msg::WrenchStamped>(
      wrench_topic, rclcpp::SystemDefaultsQoS(),
        [this, sensor_name = sensor.name](const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
          wrench_cb(sensor_name, msg);
        });
    RCLCPP_INFO(getLogger(), "Subscribed to sensor '%s' transport topic: %s",
                sensor.name.c_str(), wrench_topic.c_str());
  }

  RCLCPP_INFO(getLogger(), "Subscribed to joint state topic: %s", joint_state_topic.c_str());
  RCLCPP_INFO(getLogger(), "Initialized hardware interface: %s", info.name.c_str());

  // Resize state and command vectors (info_ was already set at the start)
  hw_positions_.resize(info_.joints.size());
  hw_velocities_.resize(info_.joints.size());
  hw_efforts_.resize(info_.joints.size());
  hw_effort_commands_.resize(info_.joints.size());
  hw_velocity_commands_.resize(info_.joints.size());
  hw_position_commands_.resize(info_.joints.size());
  cmd_msg_.data.resize(info_.joints.size());
  
  return CallbackReturn::SUCCESS;
}

CallbackReturn TopicBasedHardwareInterface::on_configure(const rclcpp_lifecycle::State& previous_state) {
  // Implementation logic for configuring the hardware interface
  RCLCPP_INFO(getLogger(), "Configuring hardware interface %s", info_.name.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn TopicBasedHardwareInterface::on_cleanup(const rclcpp_lifecycle::State& previous_state) {
  // Implementation logic for cleaning up the hardware interface
  RCLCPP_INFO(getLogger(), "Cleaning up hardware interface %s", info_.name.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn TopicBasedHardwareInterface::on_shutdown(const rclcpp_lifecycle::State& previous_state) {
  // Implementation logic for shutting down the hardware interface
  RCLCPP_INFO(getLogger(), "Shutting down hardware interface %s", info_.name.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn TopicBasedHardwareInterface::on_error(const rclcpp_lifecycle::State& previous_state) {
  // Implementation logic for handling errors in the hardware interface
    RCLCPP_INFO(getLogger(), "Error occurred in hardware interface %s", info_.name.c_str());
  return CallbackReturn::SUCCESS;
}

rclcpp::Logger TopicBasedHardwareInterface::getLogger() const {
  if (info_.name.empty()) {
    return rclcpp::get_logger("TopicBasedHardwareInterface");
  }
  return rclcpp::get_logger("TopicBasedHardwareInterface." + info_.name);
}

}  // namespace physics_sim


PLUGINLIB_EXPORT_CLASS(physics_sim::TopicBasedHardwareInterface, hardware_interface::SystemInterface)
