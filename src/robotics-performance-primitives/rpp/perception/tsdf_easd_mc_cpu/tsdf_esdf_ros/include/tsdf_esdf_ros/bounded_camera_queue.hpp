// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_BOUNDED_CAMERA_QUEUE_HPP
#define TSDF_ESDF_ROS_BOUNDED_CAMERA_QUEUE_HPP

#include <cstddef>
#include <cstdint>
#include <deque>
#include <stdexcept>

namespace tsdf_esdf_ros
{

struct CameraQueueCounters
{
  std::uint64_t accepted = 0u;
  std::uint64_t evicted = 0u;
  std::uint64_t duplicates = 0u;
  std::uint64_t out_of_order = 0u;
  std::uint64_t invalid = 0u;
  std::uint64_t stale = 0u;
};

template <typename Payload>
struct QueuedCameraSample
{
  Payload payload;
  std::uint64_t source_stamp_nanoseconds = 0u;
  std::uint64_t arrival_stamp_nanoseconds = 0u;
  std::uint64_t source_sequence = 0u;
  std::uint64_t provider_epoch = 0u;
};

template <typename Payload>
class BoundedCameraQueue
{
public:
  explicit BoundedCameraQueue(std::size_t capacity) : capacity_(capacity)
  {
    if (capacity_ == 0u) {
      throw std::invalid_argument("camera queue capacity must be positive");
    }
  }

  bool push(const QueuedCameraSample<Payload> & sample)
  {
    if (
      sample.source_stamp_nanoseconds == 0u || sample.arrival_stamp_nanoseconds == 0u ||
      sample.source_sequence == 0u || sample.provider_epoch == 0u) {
      ++counters_.invalid;
      return false;
    }
    if (!queue_.empty()) {
      const auto & last = queue_.back();
      if (
        sample.source_sequence == last.source_sequence &&
        sample.source_stamp_nanoseconds == last.source_stamp_nanoseconds) {
        ++counters_.duplicates;
        return false;
      }
      if (
        sample.source_sequence < last.source_sequence ||
        sample.source_stamp_nanoseconds < last.source_stamp_nanoseconds) {
        ++counters_.out_of_order;
        return false;
      }
    }
    if (queue_.size() == capacity_) {
      queue_.pop_front();
      ++counters_.evicted;
    }
    queue_.push_back(sample);
    ++counters_.accepted;
    return true;
  }

  void clear() { queue_.clear(); }

  std::size_t dropStaleBefore(std::uint64_t minimum_stamp_nanoseconds)
  {
    std::size_t dropped = 0u;
    while (!queue_.empty() &&
           (queue_.front().arrival_stamp_nanoseconds < minimum_stamp_nanoseconds ||
            queue_.front().source_stamp_nanoseconds < minimum_stamp_nanoseconds)) {
      queue_.pop_front();
      ++dropped;
      ++counters_.stale;
    }
    return dropped;
  }

  bool empty() const { return queue_.empty(); }
  std::size_t size() const { return queue_.size(); }
  std::size_t capacity() const { return capacity_; }
  const QueuedCameraSample<Payload> & front() const { return queue_.front(); }
  const QueuedCameraSample<Payload> & back() const { return queue_.back(); }
  const QueuedCameraSample<Payload> & at(std::size_t index) const { return queue_.at(index); }
  void erase(std::size_t index) { queue_.erase(queue_.begin() + index); }
  const CameraQueueCounters & counters() const { return counters_; }

private:
  std::size_t capacity_;
  std::deque<QueuedCameraSample<Payload>> queue_;
  CameraQueueCounters counters_;
};

}  // namespace tsdf_esdf_ros

#endif