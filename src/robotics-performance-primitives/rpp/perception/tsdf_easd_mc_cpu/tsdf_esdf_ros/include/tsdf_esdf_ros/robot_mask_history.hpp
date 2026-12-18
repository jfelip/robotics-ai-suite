// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_ROBOT_MASK_HISTORY_HPP
#define TSDF_ESDF_ROS_ROBOT_MASK_HISTORY_HPP

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <robot_geometry_mask_msgs/msg/dense_robot_mask.hpp>
#include <stdexcept>
#include <tsdf_esdf_ros/input_mapping.hpp>

namespace tsdf_esdf_ros
{

struct RobotMaskLookupResult
{
  robot_geometry_mask_msgs::msg::DenseRobotMask::ConstSharedPtr mask;
  std::uint64_t mask_stamp_nanoseconds = 0u;
  std::uint64_t abs_skew_nanoseconds = 0u;
  std::int64_t signed_skew_nanoseconds = 0;
  std::uint64_t latest_stamp_nanoseconds = 0u;
};

// Time-indexed history of DenseRobotMask messages keyed by header.stamp.
// Allows matching a depth capture to the robot pose at capture time rather
// than the newest joint state at processing time.
class RobotMaskHistory
{
public:
  explicit RobotMaskHistory(
    std::uint64_t history_window_nanoseconds = 2000000000ull, std::size_t max_entries = 256u)
  : history_window_nanoseconds_(history_window_nanoseconds), max_entries_(max_entries)
  {
    if (history_window_nanoseconds_ == 0u || max_entries_ == 0u) {
      throw std::invalid_argument("robot mask history window and capacity must be positive");
    }
  }

  bool insert(robot_geometry_mask_msgs::msg::DenseRobotMask::ConstSharedPtr mask)
  {
    if (!mask) {
      return false;
    }
    const std::uint64_t stamp_ns = timeToNanoseconds(mask->header.stamp);
    if (stamp_ns == 0u) {
      return false;
    }
    if (!entries_.empty()) {
      const std::uint64_t newest = entries_.back().stamp_ns;
      // Clear stale history if the clock jumped backwards (e.g. sim restart).
      if (stamp_ns + history_window_nanoseconds_ < newest) {
        entries_.clear();
      }
    }
    if (entries_.empty() || stamp_ns > entries_.back().stamp_ns) {
      entries_.push_back({stamp_ns, std::move(mask)});
    } else if (stamp_ns == entries_.back().stamp_ns) {
      entries_.back().mask = std::move(mask);
    } else {
      auto it = std::lower_bound(
        entries_.begin(), entries_.end(), stamp_ns,
        [](const Entry & entry, std::uint64_t value) { return entry.stamp_ns < value; });
      if (it != entries_.end() && it->stamp_ns == stamp_ns) {
        it->mask = std::move(mask);
      } else {
        entries_.insert(it, {stamp_ns, std::move(mask)});
      }
    }
    prune();
    return true;
  }

  bool findNearest(std::uint64_t target_stamp_nanoseconds, RobotMaskLookupResult * result) const
  {
    if (entries_.empty() || result == nullptr) {
      return false;
    }
    auto it = std::lower_bound(
      entries_.begin(), entries_.end(), target_stamp_nanoseconds,
      [](const Entry & entry, std::uint64_t value) { return entry.stamp_ns < value; });
    const Entry * selected = nullptr;
    if (it == entries_.begin()) {
      selected = &(*it);
    } else if (it == entries_.end()) {
      selected = &entries_.back();
    } else {
      const Entry & after = *it;
      const Entry & before = *(it - 1);
      const std::uint64_t diff_after = after.stamp_ns - target_stamp_nanoseconds;
      const std::uint64_t diff_before = target_stamp_nanoseconds - before.stamp_ns;
      selected = diff_before <= diff_after ? &before : &after;
    }
    result->mask = selected->mask;
    result->mask_stamp_nanoseconds = selected->stamp_ns;
    result->abs_skew_nanoseconds = selected->stamp_ns >= target_stamp_nanoseconds
                                     ? selected->stamp_ns - target_stamp_nanoseconds
                                     : target_stamp_nanoseconds - selected->stamp_ns;
    result->signed_skew_nanoseconds =
      selected->stamp_ns >= target_stamp_nanoseconds
        ? static_cast<std::int64_t>(selected->stamp_ns - target_stamp_nanoseconds)
        : -static_cast<std::int64_t>(target_stamp_nanoseconds - selected->stamp_ns);
    result->latest_stamp_nanoseconds = entries_.back().stamp_ns;
    return true;
  }

  void clear() { entries_.clear(); }
  bool empty() const { return entries_.empty(); }
  std::size_t size() const { return entries_.size(); }
  std::uint64_t latestStampNanoseconds() const
  {
    return entries_.empty() ? 0u : entries_.back().stamp_ns;
  }

private:
  struct Entry
  {
    std::uint64_t stamp_ns = 0u;
    robot_geometry_mask_msgs::msg::DenseRobotMask::ConstSharedPtr mask;
  };

  void prune()
  {
    while (entries_.size() > max_entries_) {
      entries_.pop_front();
    }
    if (entries_.size() <= 1u) {
      return;
    }
    const std::uint64_t newest = entries_.back().stamp_ns;
    const std::uint64_t cutoff =
      newest > history_window_nanoseconds_ ? newest - history_window_nanoseconds_ : 0u;
    while (entries_.size() > 1u && entries_.front().stamp_ns < cutoff) {
      entries_.pop_front();
    }
  }

  std::uint64_t history_window_nanoseconds_;
  std::size_t max_entries_;
  std::deque<Entry> entries_;
};

}  // namespace tsdf_esdf_ros

#endif
