// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <robot_geometry_mask_msgs/msg/dense_robot_mask.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

#include "rpp_robot_geometry_mask/robot_collision_model.hpp"
#include "rpp_robot_geometry_mask/voxel_mask_rasterizer.hpp"

namespace rpp_robot_geometry_mask
{
namespace
{

using SteadyClock = std::chrono::steady_clock;

enum class TimingStage : std::size_t
{
  kParse,
  kForwardKinematics,
  kVoxelization,
  kSerializeSend,
  kTotal,
  kCount
};

constexpr std::size_t kTimingStageCount = static_cast<std::size_t>(TimingStage::kCount);
using TimingSample = std::array<double, kTimingStageCount>;

struct TimingStatistics
{
  std::array<double, kTimingStageCount> sum_ms{};
  std::array<double, kTimingStageCount> max_ms{};
  std::size_t sample_count{0U};

  void add(const TimingSample & sample)
  {
    for (std::size_t index = 0; index < sample.size(); ++index) {
      sum_ms[index] += sample[index];
      if (sample[index] > max_ms[index]) {
        max_ms[index] = sample[index];
      }
    }
    ++sample_count;
  }
};

std::size_t timing_index(const TimingStage stage) { return static_cast<std::size_t>(stage); }

double elapsed_ms(const SteadyClock::time_point start, const SteadyClock::time_point end)
{
  return std::chrono::duration<double, std::milli>(end - start).count();
}

std::string format_bytes(const std::size_t bytes)
{
  constexpr std::array<const char *, 4> units{"B", "KiB", "MiB", "GiB"};
  double value = static_cast<double>(bytes);
  std::size_t unit_index = 0U;
  while (value >= 1024.0 && unit_index + 1U < units.size()) {
    value /= 1024.0;
    ++unit_index;
  }

  std::ostringstream output;
  if (unit_index == 0U) {
    output << bytes << ' ' << units[unit_index];
  } else {
    output << std::fixed << std::setprecision(1) << value << ' ' << units[unit_index];
  }
  return output.str();
}

std::string format_milliseconds(const double milliseconds)
{
  std::ostringstream output;
  output << std::fixed << std::setprecision(3) << milliseconds << " ms";
  return output.str();
}

std::size_t positive_dimension(const int64_t value, const std::string & name)
{
  if (value <= 0) {
    throw std::invalid_argument(name + " must be positive");
  }
  return static_cast<std::size_t>(value);
}

}  // namespace

class RobotGeometryMaskNode : public rclcpp::Node
{
public:
  RobotGeometryMaskNode() : Node("robot_geometry_mask")
  {
    // The robot and grid parameters have no defaults: a missing one stops the node at startup.
    const std::string robot_description = declare_parameter<std::string>("robot_description");
    root_link_ = declare_parameter<std::string>("robot_root_link");
    grid_frame_ = declare_parameter<std::string>("grid.frame_id", root_link_);
    const double padding = declare_parameter<double>("mask.padding");
    const double local_voxel_size = declare_parameter<double>("mask.local_voxel_size", 0.01);
    const VoxelGrid grid{
      positive_dimension(declare_parameter<int64_t>("grid.size_x"), "grid.size_x"),
      positive_dimension(declare_parameter<int64_t>("grid.size_y"), "grid.size_y"),
      positive_dimension(declare_parameter<int64_t>("grid.size_z"), "grid.size_z"),
      declare_parameter<double>("grid.origin_x"),
      declare_parameter<double>("grid.origin_y"),
      declare_parameter<double>("grid.origin_z"),
      declare_parameter<double>("grid.voxel_size")};
    const std::string joint_state_topic = declare_parameter<std::string>("joint_state_topic");
    output_topic_ = declare_parameter<std::string>("output_topic", "/robot_geometry/mask");
    const double max_publish_rate_hz = declare_parameter<double>("max_publish_rate_hz", 10.0);
    joint_state_timeout_sec_ = declare_parameter<double>("joint_state_timeout_sec", 0.5);
    debug_timing_ = declare_parameter<bool>("debug_timing", false);

    if (robot_description.empty()) {
      throw std::invalid_argument("robot_description must not be empty");
    }
    if (root_link_.empty() || grid_frame_.empty()) {
      throw std::invalid_argument("robot_root_link and grid.frame_id must not be empty");
    }
    if (!std::isfinite(max_publish_rate_hz) || max_publish_rate_hz <= 0.0) {
      throw std::invalid_argument("max_publish_rate_hz must be finite and positive");
    }
    if (!std::isfinite(joint_state_timeout_sec_) || joint_state_timeout_sec_ <= 0.0) {
      throw std::invalid_argument("joint_state_timeout_sec must be finite and positive");
    }

    model_ = std::make_unique<RobotCollisionModel>(robot_description, root_link_, padding);
    rasterizer_ =
      std::make_unique<VoxelMaskRasterizer>(grid, model_->collision_bodies(), local_voxel_size);

    const auto mask_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    publisher_ =
      create_publisher<robot_geometry_mask_msgs::msg::DenseRobotMask>(output_topic_, mask_qos);
    subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic, rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&RobotGeometryMaskNode::on_joint_state, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / max_publish_rate_hz);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&RobotGeometryMaskNode::publish_latest, this));
    if (debug_timing_) {
      timing_timer_ = create_wall_timer(
        std::chrono::seconds(1), std::bind(&RobotGeometryMaskNode::print_timing, this));
    }

    RCLCPP_INFO(
      get_logger(),
      "Robot mask ready: root=%s frame=%s grid=%zux%zux%zu payload=%zu bytes "
      "geometries=%zu local_voxel=%.4f m local_samples=%zu splat_radius=%zu",
      root_link_.c_str(), grid_frame_.c_str(), grid.size_x, grid.size_y, grid.size_z,
      rasterizer_->payload_size(), model_->collision_bodies().size(),
      rasterizer_->local_voxel_size(), rasterizer_->local_sample_count(),
      rasterizer_->splat_radius());
  }

private:
  void on_joint_state(const sensor_msgs::msg::JointState::ConstSharedPtr message)
  {
    std::lock_guard<std::mutex> lock(joint_state_mutex_);
    latest_joint_state_ = message;
    joint_state_dirty_ = true;
  }

  void publish_latest()
  {
    if (!has_mask_subscribers()) {
      return;
    }

    const auto sequence_start = SteadyClock::now();
    const auto parse_start = sequence_start;
    sensor_msgs::msg::JointState::ConstSharedPtr joint_state;
    {
      std::lock_guard<std::mutex> lock(joint_state_mutex_);
      if (!joint_state_dirty_ || !latest_joint_state_) {
        return;
      }
      joint_state = latest_joint_state_;
      joint_state_dirty_ = false;
    }

    if (joint_state->header.stamp.sec == 0 && joint_state->header.stamp.nanosec == 0U) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Dropping joint state with zero timestamp");
      return;
    }
    const rclcpp::Time source_stamp(joint_state->header.stamp, get_clock()->get_clock_type());
    const rclcpp::Duration source_age = now() - source_stamp;
    if (source_age.seconds() > joint_state_timeout_sec_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Dropping stale joint state (age %.3f s)",
        source_age.seconds());
      return;
    }

    std::unordered_map<std::string, double> positions;
    positions.reserve(joint_state->name.size());
    if (joint_state->position.size() < joint_state->name.size()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Dropping joint state with missing positions");
      return;
    }
    for (std::size_t index = 0; index < joint_state->name.size(); ++index) {
      positions[joint_state->name[index]] = joint_state->position[index];
    }
    TimingSample timing{};
    timing[timing_index(TimingStage::kParse)] = elapsed_ms(parse_start, SteadyClock::now());

    try {
      const auto fk_start = SteadyClock::now();
      model_->update(positions);
      timing[timing_index(TimingStage::kForwardKinematics)] =
        elapsed_ms(fk_start, SteadyClock::now());

      const auto voxelization_start = SteadyClock::now();
      RasterizedMask rasterized = rasterizer_->rasterize(model_->collision_bodies());
      timing[timing_index(TimingStage::kVoxelization)] =
        elapsed_ms(voxelization_start, SteadyClock::now());
      timing[timing_index(TimingStage::kSerializeSend)] =
        publish_mask(*joint_state, std::move(rasterized));
      timing[timing_index(TimingStage::kTotal)] = elapsed_ms(sequence_start, SteadyClock::now());
      if (debug_timing_) {
        timing_statistics_.add(timing);
      }
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Robot mask update failed: %s", error.what());
    }
  }

  double publish_mask(const sensor_msgs::msg::JointState & joint_state, RasterizedMask rasterized)
  {
    const VoxelGrid & grid = rasterizer_->grid();
    robot_geometry_mask_msgs::msg::DenseRobotMask message;
    message.header.stamp = joint_state.header.stamp;
    message.header.frame_id = grid_frame_;
    message.generated_stamp = now();
    message.sequence = sequence_++;
    message.size_x = static_cast<uint32_t>(grid.size_x);
    message.size_y = static_cast<uint32_t>(grid.size_y);
    message.size_z = static_cast<uint32_t>(grid.size_z);
    message.origin.x = grid.origin_x;
    message.origin.y = grid.origin_y;
    message.origin.z = grid.origin_z;
    message.voxel_size = static_cast<float>(grid.voxel_size);
    message.padding = static_cast<float>(model_->collision_bodies().front().body->getPadding());
    message.encoding = robot_geometry_mask_msgs::msg::DenseRobotMask::ENCODING_BITPACKED_LSB0;
    message.data = std::move(rasterized.data);
    const auto publish_start = SteadyClock::now();
    publisher_->publish(std::move(message));
    const double publish_ms = elapsed_ms(publish_start, SteadyClock::now());
    RCLCPP_DEBUG(
      get_logger(), "Published robot mask sequence=%lu occupied=%zu", sequence_ - 1U,
      rasterized.occupied_count);
    return publish_ms;
  }

  bool has_mask_subscribers() const
  {
    return publisher_->get_subscription_count() > 0U ||
           publisher_->get_intra_process_subscription_count() > 0U;
  }

  void print_timing()
  {
    if (timing_statistics_.sample_count == 0U) {
      if (!has_mask_subscribers()) {
        RCLCPP_INFO(
          get_logger(),
          "Robot mask idle: %s has no subscribers; FK, voxelization, and publishing are skipped",
          output_topic_.c_str());
      } else {
        RCLCPP_INFO(
          get_logger(),
          "Robot mask timing: subscriber connected but no completed sequences in the last 1 s; "
          "waiting for a fresh valid joint state");
      }
      return;
    }

    const auto average = [this](const TimingStage stage) {
      return timing_statistics_.sum_ms[timing_index(stage)] /
             static_cast<double>(timing_statistics_.sample_count);
    };
    const auto maximum = [this](const TimingStage stage) {
      return timing_statistics_.max_ms[timing_index(stage)];
    };

    constexpr int metric_width = 18;
    constexpr int value_width = 14;
    const std::string separator = "+--------------------+----------------+----------------+";
    std::ostringstream table;
    const auto add_row = [&table](
                           const std::string & metric, const std::string & average_value,
                           const std::string & maximum_value) {
      table << "| " << std::left << std::setw(metric_width) << metric << " | "
            << std::setw(value_width) << average_value << " | " << std::setw(value_width)
            << maximum_value << " |\n";
    };
    table << separator << '\n';
    add_row("Metric / stage", "Average", "Maximum");
    table << separator << '\n';
    add_row("Samples", std::to_string(timing_statistics_.sample_count), "-");
    add_row("Message payload", format_bytes(rasterizer_->payload_size()), "-");
    table << separator << '\n';
    add_row(
      "Message parse", format_milliseconds(average(TimingStage::kParse)),
      format_milliseconds(maximum(TimingStage::kParse)));
    add_row(
      "Robot FK", format_milliseconds(average(TimingStage::kForwardKinematics)),
      format_milliseconds(maximum(TimingStage::kForwardKinematics)));
    add_row(
      "Voxelization", format_milliseconds(average(TimingStage::kVoxelization)),
      format_milliseconds(maximum(TimingStage::kVoxelization)));
    add_row(
      "Serialize / send", format_milliseconds(average(TimingStage::kSerializeSend)),
      format_milliseconds(maximum(TimingStage::kSerializeSend)));
    add_row(
      "Total", format_milliseconds(average(TimingStage::kTotal)),
      format_milliseconds(maximum(TimingStage::kTotal)));
    table << separator;
    const std::string telemetry = table.str();
    RCLCPP_INFO(get_logger(), "Robot mask telemetry:\n%s", telemetry.c_str());
    timing_statistics_ = TimingStatistics{};
  }

  std::string root_link_;
  std::string grid_frame_;
  std::string output_topic_;
  double joint_state_timeout_sec_{0.5};
  bool debug_timing_{false};
  uint64_t sequence_{0U};
  TimingStatistics timing_statistics_;
  std::unique_ptr<RobotCollisionModel> model_;
  std::unique_ptr<VoxelMaskRasterizer> rasterizer_;
  rclcpp::Publisher<robot_geometry_mask_msgs::msg::DenseRobotMask>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr timing_timer_;
  std::mutex joint_state_mutex_;
  sensor_msgs::msg::JointState::ConstSharedPtr latest_joint_state_;
  bool joint_state_dirty_{false};
};

}  // namespace rpp_robot_geometry_mask

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<rpp_robot_geometry_mask::RobotGeometryMaskNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("robot_geometry_mask"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}