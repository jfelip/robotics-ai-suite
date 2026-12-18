// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_FIELD_STREAM_RUNTIME_HPP
#define TSDF_ESDF_ROS_FIELD_STREAM_RUNTIME_HPP

#include <builtin_interfaces/msg/time.hpp>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>
#include <tsdf_esdf_ros/product_storage.hpp>

namespace tsdf_esdf_ros
{

class OwnedFieldStreamRuntime
{
public:
  enum class State
  {
    kUnconfigured,
    kConfigured,
    kActive
  };
  typedef std::function<void(
    const tsdf_esdf_msgs::msg::TsdfProduct &, const tsdf_esdf_msgs::msg::EsdfProduct &)>
    PublishCallback;

  OwnedFieldStreamRuntime()
  : state_(State::kUnconfigured),
    published_count_(0u),
    dropped_count_(0u),
    last_sequence_(0u),
    cache_generation_(0u),
    truncation_distance_m_(0.0f)
  {
  }

  void configure(
    const tsdf_esdf::Grid & grid, std::uint64_t cache_generation, float truncation_distance_m,
    const PublishCallback & publish)
  {
    if (!publish || cache_generation == 0u || truncation_distance_m <= 0.0f) {
      throw std::invalid_argument("field stream configuration is incomplete");
    }
    storage_.prepare(grid);
    grid_.reset(new tsdf_esdf::Grid(grid));
    cache_generation_ = cache_generation;
    truncation_distance_m_ = truncation_distance_m;
    publish_ = publish;
    last_sequence_ = 0u;
    state_ = State::kConfigured;
  }

  void activate()
  {
    if (state_ != State::kConfigured) {
      throw std::logic_error("field stream is not configured");
    }
    state_ = State::kActive;
  }

  void deactivate()
  {
    if (state_ == State::kActive) {
      state_ = State::kConfigured;
    }
  }

  void resetForReconnect()
  {
    state_ = State::kUnconfigured;
    last_sequence_ = 0u;
    last_error_.clear();
  }

  bool process(
    const tsdf_esdf::FieldSnapshot & snapshot, const std::string & field_instance_id,
    const builtin_interfaces::msg::Time & stamp)
  {
    if (
      state_ != State::kActive || snapshot.metadata().sequence == 0u ||
      (last_sequence_ != 0u && snapshot.metadata().sequence <= last_sequence_)) {
      ++dropped_count_;
      last_error_ = "inactive or non-monotonic snapshot";
      return false;
    }
    try {
      storage_.prepare(*grid_);
      OwnedProductStorage::WriteSession write = storage_.beginWrite();
      write.populateFromSnapshot(
        snapshot, field_instance_id, cache_generation_, truncation_distance_m_, stamp);
      write.commit();
      last_sequence_ = snapshot.metadata().sequence;
      publish_(storage_.tsdf(), storage_.esdf());
      ++published_count_;
      return true;
    } catch (const std::exception & error) {
      ++dropped_count_;
      last_error_ = error.what();
      return false;
    }
  }

  State state() const { return state_; }
  std::uint64_t publishedCount() const { return published_count_; }
  std::uint64_t droppedCount() const { return dropped_count_; }
  std::uint64_t lastSequence() const { return last_sequence_; }
  const std::string & lastError() const { return last_error_; }

private:
  State state_;
  std::unique_ptr<tsdf_esdf::Grid> grid_;
  OwnedProductStorage storage_;
  PublishCallback publish_;
  std::uint64_t published_count_;
  std::uint64_t dropped_count_;
  std::uint64_t last_sequence_;
  std::uint64_t cache_generation_;
  float truncation_distance_m_;
  std::string last_error_;
};

}  // namespace tsdf_esdf_ros

#endif
