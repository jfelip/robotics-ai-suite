// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_ASYNCHRONOUS_CAMERA_MATCHER_HPP
#define TSDF_ESDF_ROS_ASYNCHRONOUS_CAMERA_MATCHER_HPP

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <tsdf_esdf_ros/bounded_camera_queue.hpp>
#include <vector>

namespace tsdf_esdf_ros
{

template <typename Payload>
struct MatchedCameraCohort
{
  std::vector<QueuedCameraSample<Payload>> samples;
  std::uint64_t minimum_source_stamp_nanoseconds = 0u;
  std::uint64_t maximum_source_stamp_nanoseconds = 0u;
  std::uint64_t measured_skew_nanoseconds = 0u;
  std::uint64_t provider_epoch = 0u;
};

template <typename Payload>
class AsynchronousCameraMatcher
{
public:
  explicit AsynchronousCameraMatcher(std::uint64_t max_skew_nanoseconds, bool prefer_newest = false)
  : max_skew_nanoseconds_(max_skew_nanoseconds),
    best_indices_(),
    best_skew_(std::numeric_limits<std::uint64_t>::max()),
    best_max_stamp_(std::numeric_limits<std::uint64_t>::max()),
    best_min_stamp_(std::numeric_limits<std::uint64_t>::max()),
    prefer_newest_(prefer_newest)
  {
    if (max_skew_nanoseconds_ == 0u) {
      throw std::invalid_argument("matcher skew bound must be positive");
    }
  }

  bool match(
    const std::vector<BoundedCameraQueue<Payload> *> & queues,
    MatchedCameraCohort<Payload> * result)
  {
    if (queues.empty() || result == nullptr) {
      return false;
    }
    for (auto * queue : queues) {
      if (queue == nullptr || queue->empty()) {
        return false;
      }
    }
    best_indices_.assign(queues.size(), 0u);
    best_skew_ = std::numeric_limits<std::uint64_t>::max();
    best_max_stamp_ = std::numeric_limits<std::uint64_t>::max();
    best_min_stamp_ = 0u;
    std::vector<std::size_t> indices(queues.size(), 0u);
    search(queues, 0u, indices, 0u, 0u, 0u);
    if (best_skew_ == std::numeric_limits<std::uint64_t>::max()) {
      return false;
    }

    result->samples.clear();
    result->samples.reserve(queues.size());
    result->minimum_source_stamp_nanoseconds = std::numeric_limits<std::uint64_t>::max();
    result->maximum_source_stamp_nanoseconds = 0u;
    result->provider_epoch = queues.front()->at(best_indices_.front()).provider_epoch;
    for (std::size_t i = 0u; i < queues.size(); ++i) {
      result->samples.push_back(queues[i]->at(best_indices_[i]));
      result->minimum_source_stamp_nanoseconds = std::min(
        result->minimum_source_stamp_nanoseconds, result->samples.back().source_stamp_nanoseconds);
      result->maximum_source_stamp_nanoseconds = std::max(
        result->maximum_source_stamp_nanoseconds, result->samples.back().source_stamp_nanoseconds);
    }
    result->measured_skew_nanoseconds = best_skew_;
    for (std::size_t i = 0u; i < queues.size(); ++i) {
      queues[i]->erase(best_indices_[i]);
    }
    return true;
  }

private:
  void search(
    const std::vector<BoundedCameraQueue<Payload> *> & queues, std::size_t depth,
    std::vector<std::size_t> & indices, std::uint64_t minimum_stamp, std::uint64_t maximum_stamp,
    std::uint64_t provider_epoch)
  {
    if (depth == queues.size()) {
      const std::uint64_t skew = maximum_stamp - minimum_stamp;
      const bool better =
        best_skew_ == std::numeric_limits<std::uint64_t>::max() ||
        (prefer_newest_
           ? (minimum_stamp > best_min_stamp_ ||
              (minimum_stamp == best_min_stamp_ &&
               (skew < best_skew_ || (skew == best_skew_ && maximum_stamp > best_max_stamp_))))
           : (skew < best_skew_ || (skew == best_skew_ && (maximum_stamp < best_max_stamp_ ||
                                                           (maximum_stamp == best_max_stamp_ &&
                                                            indices < best_indices_)))));
      if (skew <= max_skew_nanoseconds_ && better) {
        best_indices_ = indices;
        best_skew_ = skew;
        best_max_stamp_ = maximum_stamp;
        best_min_stamp_ = minimum_stamp;
      }
      return;
    }
    for (std::size_t index = 0u; index < queues[depth]->size(); ++index) {
      const auto & sample = queues[depth]->at(index);
      if (depth != 0u && sample.provider_epoch != provider_epoch) {
        continue;
      }
      const std::uint64_t next_min = depth == 0u
                                       ? sample.source_stamp_nanoseconds
                                       : std::min(minimum_stamp, sample.source_stamp_nanoseconds);
      const std::uint64_t next_max = depth == 0u
                                       ? sample.source_stamp_nanoseconds
                                       : std::max(maximum_stamp, sample.source_stamp_nanoseconds);
      if (next_max - next_min > max_skew_nanoseconds_) {
        continue;
      }
      indices[depth] = index;
      search(
        queues, depth + 1u, indices, next_min, next_max,
        depth == 0u ? sample.provider_epoch : provider_epoch);
    }
  }

  std::uint64_t max_skew_nanoseconds_;
  std::vector<std::size_t> best_indices_;
  std::uint64_t best_skew_;
  std::uint64_t best_max_stamp_;
  std::uint64_t best_min_stamp_;
  bool prefer_newest_;
};

}  // namespace tsdf_esdf_ros

#endif