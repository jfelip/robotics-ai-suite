// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "franka_continuous_gripper/franka_gripper_controller_node.hpp"

#include <cmath>
#include <functional>
#include <stdexcept>
#include <utility>

#include "franka_continuous_gripper/initial_state.hpp"
#include "franka_continuous_gripper/libfranka_gripper_backend.hpp"

namespace franka_continuous_gripper {
namespace {

constexpr auto kServiceTimeout = std::chrono::seconds(5);
constexpr auto kHomingWaitPeriod = std::chrono::milliseconds(50);

bool finitePositive(double value) {
  return std::isfinite(value) && value > 0.0;
}

std::uint8_t publishedMode(ControlMode mode) {
  switch (mode) {
    case ControlMode::kPosition:
      return franka_continuous_gripper_msgs::msg::GripperState::POSITION;
    case ControlMode::kVelocity:
      return franka_continuous_gripper_msgs::msg::GripperState::VELOCITY;
    case ControlMode::kEffort:
      return franka_continuous_gripper_msgs::msg::GripperState::EFFORT;
    case ControlMode::kStopped:
    case ControlMode::kHoming:
      return franka_continuous_gripper_msgs::msg::GripperState::STOPPED;
  }
  return franka_continuous_gripper_msgs::msg::GripperState::STOPPED;
}

}  // namespace

FrankaGripperControllerNode::FrankaGripperControllerNode(const rclcpp::NodeOptions& options)
    : Node("franka_continuous_gripper", options) {
  const auto robot_ip = declare_parameter<std::string>("robot_ip", "");
  joint_names_ =
      declare_parameter<std::vector<std::string>>("joint_names", std::vector<std::string>{});
  const double state_rate = declare_parameter<double>("state_rate", 100.0);
  const double velocity_filter_alpha = declare_parameter<double>("velocity_filter_alpha", 0.2);
  const int reconnect_after_failures = declare_parameter<int>("reconnect_after_failures", 10);
  const double reconnect_backoff_s = declare_parameter<double>("reconnect_backoff_s", 1.0);
  const bool home_on_start = declare_parameter<bool>("home_on_start", false);

  if (robot_ip.empty()) {
    throw std::invalid_argument("robot_ip must not be empty");
  }
  if (joint_names_.size() != 2) {
    throw std::invalid_argument("joint_names must contain exactly two finger joints");
  }
  validateParameters(state_rate, velocity_filter_alpha);
  if (reconnect_after_failures < 1) {
    throw std::invalid_argument("reconnect_after_failures must be at least 1");
  }
  if (!finitePositive(reconnect_backoff_s)) {
    throw std::invalid_argument("reconnect_backoff_s must be finite and positive");
  }
  reconnect_after_failures_ = reconnect_after_failures;
  reconnect_backoff_ = std::chrono::duration<double>(reconnect_backoff_s);

  RCLCPP_INFO(get_logger(), "Connecting to the Franka Hand at %s", robot_ip.c_str());
  backend_ = std::make_shared<LibfrankaGripperBackend>(robot_ip);
  if (home_on_start) {
    RCLCPP_WARN(get_logger(), "Startup homing explicitly authorized; the Franka Hand may move");
  }
  const auto initial_state = readInitialGripperState(*backend_, home_on_start);
  nominal_max_width_ = initial_state.max_width;
  {
    std::lock_guard<std::mutex> lock(published_state_mutex_);
    published_state_.backend = initial_state;
    published_state_.valid = true;
  }
  worker_ =
      std::make_unique<GripperCommandWorker>(backend_, readWorkerConfig(initial_state.max_width));

  position_subscription_ = create_subscription<std_msgs::msg::Float64>(
      "~/command/position", rclcpp::QoS(1), [this](const std_msgs::msg::Float64& message) {
        if (!worker_->submitPosition(message.data)) {
          logRejectedCommand("position");
        }
      });
  velocity_subscription_ = create_subscription<std_msgs::msg::Float64>(
      "~/command/velocity", rclcpp::QoS(1), [this](const std_msgs::msg::Float64& message) {
        if (!worker_->submitVelocity(message.data)) {
          logRejectedCommand("velocity");
        }
      });
  effort_subscription_ = create_subscription<std_msgs::msg::Float64>(
      "~/command/effort", rclcpp::QoS(1), [this](const std_msgs::msg::Float64& message) {
        if (!worker_->submitEffort(message.data)) {
          logRejectedCommand("effort");
        }
      });

  stop_service_ = create_service<std_srvs::srv::Trigger>(
      "~/stop", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>&,
                       std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        stopService(response);
      });
  homing_server_ = rclcpp_action::create_server<Homing>(
      this, "~/homing",
      std::bind(&FrankaGripperControllerNode::handleHomingGoal, this, std::placeholders::_1,
                std::placeholders::_2),
      std::bind(&FrankaGripperControllerNode::handleHomingCancel, this, std::placeholders::_1),
      std::bind(&FrankaGripperControllerNode::handleHomingAccepted, this, std::placeholders::_1));

  state_publisher_ =
      create_publisher<franka_continuous_gripper_msgs::msg::GripperState>("~/state", 10);
  joint_state_publisher_ = create_publisher<sensor_msgs::msg::JointState>("~/joint_states", 10);
  publish_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / state_rate),
                                     std::bind(&FrankaGripperControllerNode::publishState, this));
  startStatePolling(state_rate, velocity_filter_alpha);
  RCLCPP_INFO(get_logger(), "Connected to the Franka Hand (max width %.4f m)",
              initial_state.max_width);
}

FrankaGripperControllerNode::~FrankaGripperControllerNode() {
  {
    std::lock_guard<std::mutex> lock(poll_mutex_);
    stop_polling_ = true;
  }
  poll_condition_.notify_all();
  if (state_poll_thread_.joinable()) {
    state_poll_thread_.join();
  }
  if (worker_) {
    const auto sequence = worker_->submitStop();
    worker_->waitUntilComplete(
        sequence, std::chrono::duration_cast<std::chrono::milliseconds>(kServiceTimeout));
  }
  {
    std::lock_guard<std::mutex> lock(homing_mutex_);
    if (homing_thread_.joinable()) {
      homing_thread_.join();
    }
  }
  if (worker_) {
    worker_->shutdown();
  }
}

GripperCommandWorkerConfig FrankaGripperControllerNode::readWorkerConfig(double max_width) {
  GripperCommandWorkerConfig config;
  config.max_width = max_width;
  config.position_speed = declare_parameter<double>("position_speed", 0.05);
  config.position_tolerance = declare_parameter<double>("position_tolerance", 0.0005);
  config.max_velocity = declare_parameter<double>("max_velocity", 0.10);
  config.velocity_deadband = declare_parameter<double>("velocity_deadband", 0.001);
  config.velocity_change_threshold = declare_parameter<double>("velocity_change_threshold", 0.003);
  config.effort_grasp_speed = declare_parameter<double>("effort_grasp_speed", 0.03);
  config.effort_release_speed = declare_parameter<double>("effort_release_speed", 0.03);
  config.effort_grasp_width = declare_parameter<double>("effort_grasp_width", 0.0);
  config.effort_deadband = declare_parameter<double>("effort_deadband", 1.0);
  config.effort_change_threshold = declare_parameter<double>("effort_change_threshold", 1.0);
  config.max_effort = declare_parameter<double>("max_effort", 40.0);
  config.epsilon_inner = declare_parameter<double>("epsilon_inner", 0.005);
  config.epsilon_outer = declare_parameter<double>("epsilon_outer", 0.005);
  config.command_timeout =
      std::chrono::duration<double>(declare_parameter<double>("command_timeout", 0.25));
  config.position_watchdog_enabled = declare_parameter<bool>("position_watchdog_enabled", false);
  config.velocity_watchdog_enabled = declare_parameter<bool>("velocity_watchdog_enabled", true);
  config.effort_watchdog_enabled = declare_parameter<bool>("effort_watchdog_enabled", true);

  const auto require_positive = [](double value, const char* name) {
    if (!finitePositive(value)) {
      throw std::invalid_argument(std::string(name) + " must be finite and positive");
    }
  };
  const auto require_nonnegative = [](double value, const char* name) {
    if (!std::isfinite(value) || value < 0.0) {
      throw std::invalid_argument(std::string(name) + " must be finite and nonnegative");
    }
  };
  require_positive(config.position_speed, "position_speed");
  require_nonnegative(config.position_tolerance, "position_tolerance");
  require_positive(config.max_velocity, "max_velocity");
  require_nonnegative(config.velocity_deadband, "velocity_deadband");
  require_nonnegative(config.velocity_change_threshold, "velocity_change_threshold");
  require_positive(config.effort_grasp_speed, "effort_grasp_speed");
  require_positive(config.effort_release_speed, "effort_release_speed");
  require_nonnegative(config.effort_deadband, "effort_deadband");
  require_nonnegative(config.effort_change_threshold, "effort_change_threshold");
  require_positive(config.max_effort, "max_effort");
  require_positive(config.command_timeout.count(), "command_timeout");
  if (config.velocity_deadband >= config.max_velocity) {
    throw std::invalid_argument("velocity_deadband must be less than max_velocity");
  }
  if (config.position_speed > config.max_velocity ||
      config.effort_grasp_speed > config.max_velocity ||
      config.effort_release_speed > config.max_velocity) {
    throw std::invalid_argument("configured move and grasp speeds must not exceed max_velocity");
  }
  if (config.effort_deadband >= config.max_effort) {
    throw std::invalid_argument("effort_deadband must be less than max_effort");
  }
  if (!std::isfinite(config.effort_grasp_width) || config.effort_grasp_width < 0.0 ||
      config.effort_grasp_width > max_width) {
    throw std::invalid_argument("effort_grasp_width must be within the hardware width range");
  }
  if (!std::isfinite(config.epsilon_inner) || config.epsilon_inner < 0.0 ||
      !std::isfinite(config.epsilon_outer) || config.epsilon_outer < 0.0) {
    throw std::invalid_argument("grasp epsilon values must be finite and nonnegative");
  }
  return config;
}

void FrankaGripperControllerNode::validateParameters(double state_rate,
                                                     double velocity_filter_alpha) const {
  if (!finitePositive(state_rate)) {
    throw std::invalid_argument("state_rate must be finite and positive");
  }
  if (!std::isfinite(velocity_filter_alpha) || velocity_filter_alpha <= 0.0 ||
      velocity_filter_alpha > 1.0) {
    throw std::invalid_argument("velocity_filter_alpha must be in (0, 1]");
  }
}

void FrankaGripperControllerNode::startStatePolling(double state_rate,
                                                    double velocity_filter_alpha) {
  state_poll_thread_ =
      std::thread(&FrankaGripperControllerNode::pollState, this, state_rate, velocity_filter_alpha);
}

bool FrankaGripperControllerNode::isPlausibleState(const GripperBackendState& state) const {
  if (!std::isfinite(state.width) || !std::isfinite(state.max_width)) {
    return false;
  }
  // A degraded libfranka link can return corrupted (e.g. doubled) widths; reject
  // readings whose max width strays far from the value reported at startup.
  const double lower = nominal_max_width_ * 0.5;
  const double upper = nominal_max_width_ * 1.5;
  if (state.max_width < lower || state.max_width > upper) {
    return false;
  }
  return state.width >= -1e-3 && state.width <= upper;
}

void FrankaGripperControllerNode::pollState(double state_rate, double velocity_filter_alpha) {
  VelocityEstimator estimator(velocity_filter_alpha);
  const auto period = std::chrono::duration<double>(1.0 / state_rate);
  int consecutive_failures = 0;
  bool reconnect_attempted = false;
  auto last_reconnect_attempt = std::chrono::steady_clock::now();
  while (rclcpp::ok()) {
    const auto cycle_start = std::chrono::steady_clock::now();
    try {
      const auto state = backend_->readOnce();
      if (!isPlausibleState(state)) {
        throw std::runtime_error("implausible gripper reading (max_width " +
                                 std::to_string(state.max_width) + " m)");
      }
      consecutive_failures = 0;
      const double velocity = estimator.update(state.width, cycle_start);
      worker_->updateMaxWidth(state.max_width);
      std::lock_guard<std::mutex> lock(published_state_mutex_);
      published_state_ = PublishedState{state, velocity, true};
    } catch (const std::exception& exception) {
      ++consecutive_failures;
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Failed to read gripper state: %s",
                            exception.what());
      {
        // Stop publishing stale/corrupt state while the link is down.
        std::lock_guard<std::mutex> lock(published_state_mutex_);
        published_state_.valid = false;
      }
      if (consecutive_failures >= reconnect_after_failures_ &&
          (!reconnect_attempted ||
           std::chrono::duration<double>(cycle_start - last_reconnect_attempt) >=
               reconnect_backoff_)) {
        reconnect_attempted = true;
        last_reconnect_attempt = cycle_start;
        RCLCPP_WARN(get_logger(),
                    "Gripper link down after %d consecutive failures; reconnecting to the "
                    "Franka Hand",
                    consecutive_failures);
        if (backend_->reconnect()) {
          RCLCPP_INFO(get_logger(), "Reconnected to the Franka Hand");
          consecutive_failures = 0;
        } else {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                                "Gripper reconnect attempt failed; will retry");
        }
      }
    }

    std::unique_lock<std::mutex> lock(poll_mutex_);
    if (poll_condition_.wait_until(lock, cycle_start + period,
                                   [this]() { return stop_polling_; })) {
      break;
    }
  }
}

void FrankaGripperControllerNode::publishState() {
  PublishedState state;
  {
    std::lock_guard<std::mutex> lock(published_state_mutex_);
    state = published_state_;
  }
  if (!state.valid) {
    return;
  }
  const auto worker_state = worker_->state();
  if (!worker_state.last_error.empty() && worker_state.last_error != last_logged_worker_error_) {
    RCLCPP_ERROR(get_logger(), "Gripper command failed: %s", worker_state.last_error.c_str());
    last_logged_worker_error_ = worker_state.last_error;
  }
  const auto stamp = now();

  franka_continuous_gripper_msgs::msg::GripperState message;
  message.stamp = stamp;
  message.position = state.backend.width;
  message.velocity = state.velocity;
  message.commanded_effort = worker_state.commanded_effort;
  message.max_width = state.backend.max_width;
  message.is_grasped = state.backend.is_grasped;
  message.active_mode = publishedMode(worker_state.active_mode);
  message.moving = worker_state.moving;
  state_publisher_->publish(message);

  sensor_msgs::msg::JointState joint_state;
  joint_state.header.stamp = stamp;
  joint_state.name = joint_names_;
  joint_state.position = {state.backend.width / 2.0, state.backend.width / 2.0};
  joint_state.velocity = {state.velocity / 2.0, state.velocity / 2.0};
  joint_state_publisher_->publish(joint_state);
}

void FrankaGripperControllerNode::stopService(
    const std::shared_ptr<std_srvs::srv::Trigger::Response>& response) {
  const auto sequence = worker_->submitStop();
  response->success = worker_->waitUntilComplete(
      sequence, std::chrono::duration_cast<std::chrono::milliseconds>(kServiceTimeout));
  const auto state = worker_->state();
  if (response->success &&
      (state.completed_sequence != sequence || state.active_mode != ControlMode::kStopped ||
       !state.last_operation_succeeded)) {
    response->success = false;
  }
  response->message =
      response->success
          ? "Gripper stopped"
          : (state.last_error.empty() ? "Stop timed out or was superseded" : state.last_error);
}

rclcpp_action::GoalResponse FrankaGripperControllerNode::handleHomingGoal(
    const rclcpp_action::GoalUUID&,
    std::shared_ptr<const Homing::Goal>) {
  if (homing_active_.exchange(true)) {
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse FrankaGripperControllerNode::handleHomingCancel(
    const std::shared_ptr<GoalHandleHoming>&) {
  worker_->submitStop();
  return rclcpp_action::CancelResponse::ACCEPT;
}

void FrankaGripperControllerNode::handleHomingAccepted(
    const std::shared_ptr<GoalHandleHoming>& goal_handle) {
  std::lock_guard<std::mutex> lock(homing_mutex_);
  if (homing_thread_.joinable()) {
    homing_thread_.join();
  }
  homing_thread_ = std::thread(&FrankaGripperControllerNode::executeHoming, this, goal_handle);
}

void FrankaGripperControllerNode::executeHoming(
    const std::shared_ptr<GoalHandleHoming>& goal_handle) {
  const auto sequence = worker_->submitHoming();
  while (rclcpp::ok() && !worker_->waitUntilComplete(sequence, kHomingWaitPeriod)) {
    if (goal_handle->is_canceling()) {
      const auto stop_sequence = worker_->submitStop();
      worker_->waitUntilComplete(
          stop_sequence, std::chrono::duration_cast<std::chrono::milliseconds>(kServiceTimeout));
      auto result = std::make_shared<Homing::Result>();
      result->success = false;
      result->error = "Homing canceled";
      goal_handle->canceled(result);
      homing_active_ = false;
      return;
    }
    auto feedback = std::make_shared<Homing::Feedback>();
    {
      std::lock_guard<std::mutex> lock(published_state_mutex_);
      feedback->current_width = published_state_.backend.width;
    }
    goal_handle->publish_feedback(feedback);
  }

  if (goal_handle->is_canceling()) {
    const auto stop_sequence = worker_->submitStop();
    worker_->waitUntilComplete(
        stop_sequence, std::chrono::duration_cast<std::chrono::milliseconds>(kServiceTimeout));
    auto result = std::make_shared<Homing::Result>();
    result->success = false;
    result->error = "Homing canceled";
    goal_handle->canceled(result);
    homing_active_ = false;
    return;
  }

  const auto state = worker_->state();
  auto result = std::make_shared<Homing::Result>();
  result->success = state.completed_sequence == sequence && state.last_operation_succeeded;
  result->error = result->success
                      ? ""
                      : (state.last_error.empty() ? "Homing was superseded by a newer command"
                                                  : state.last_error);
  if (result->success) {
    goal_handle->succeed(result);
  } else {
    goal_handle->abort(result);
  }
  homing_active_ = false;
}

void FrankaGripperControllerNode::logRejectedCommand(const char* command_name) {
  RCLCPP_WARN(get_logger(), "Rejected non-finite %s command", command_name);
}

}  // namespace franka_continuous_gripper