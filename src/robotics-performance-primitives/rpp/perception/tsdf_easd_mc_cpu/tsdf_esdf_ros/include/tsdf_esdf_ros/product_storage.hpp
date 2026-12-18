// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_PRODUCT_STORAGE_HPP
#define TSDF_ESDF_ROS_PRODUCT_STORAGE_HPP

#include <builtin_interfaces/msg/time.hpp>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <tsdf_esdf/field/product_views.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>
#include <tsdf_esdf_msgs/msg/capture_provenance.hpp>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <tsdf_esdf_msgs/msg/grid_metadata.hpp>
#include <tsdf_esdf_msgs/msg/tsdf_product.hpp>
#include <tsdf_esdf_ros/product_validation.hpp>

namespace tsdf_esdf_ros
{

inline void populateGridMetadata(
  const tsdf_esdf::Grid & grid, tsdf_esdf_msgs::msg::GridMetadata * metadata);

class OwnedProductStorage
{
  enum class State
  {
    kUnprepared,
    kWritable,
    kWriting,
    kCommitted
  };

public:
  class WriteSession
  {
  public:
    WriteSession(const WriteSession &) = delete;
    WriteSession & operator=(const WriteSession &) = delete;

    WriteSession(WriteSession && other) : storage_(other.storage_), active_(other.active_)
    {
      other.storage_ = 0;
      other.active_ = false;
    }

    ~WriteSession() { discard(); }

    tsdf_esdf_msgs::msg::TsdfProduct & tsdf()
    {
      requireActive();
      return storage_->tsdf_;
    }

    tsdf_esdf_msgs::msg::EsdfProduct & esdf()
    {
      requireActive();
      return storage_->esdf_;
    }

    tsdf_esdf::MutableTsdfProductView tsdfView()
    {
      requireActive();
      return storage_->tsdfView();
    }

    tsdf_esdf::MutableEsdfProductView esdfView()
    {
      requireActive();
      return storage_->esdfView();
    }

    // Populate the final ROS arrays directly. This is the canonical owned
    // path and can also be used by a future loan-backed storage provider.
    void populateFromSnapshot(
      const tsdf_esdf::FieldSnapshot & snapshot, const std::string & field_instance_id,
      std::uint64_t cache_generation, float truncation_distance_m,
      const builtin_interfaces::msg::Time & stamp)
    {
      requireActive();
      const tsdf_esdf::FieldProductMetadata & m = snapshot.metadata();
      if (
        snapshot.voxelCount() != storage_->count_ || field_instance_id.empty() ||
        field_instance_id.size() > 64u || m.sequence == 0u || cache_generation == 0u ||
        m.source_frame_id.empty() || !std::isfinite(truncation_distance_m) ||
        truncation_distance_m <= 0.0f) {
        throw std::invalid_argument("FieldSnapshot metadata is incomplete");
      }
      populateGridMetadata(snapshot.grid(), &storage_->tsdf_.grid);
      storage_->esdf_.grid = storage_->tsdf_.grid;
      storage_->tsdf_.grid.configuration_id = m.configuration_version;
      storage_->tsdf_.grid.cache_generation = cache_generation;
      storage_->tsdf_.grid.configuration_commit_sequence = m.configuration_version;
      storage_->esdf_.grid = storage_->tsdf_.grid;

      storage_->tsdf_.schema_version = limits::kSchemaVersion;
      storage_->esdf_.schema_version = limits::kSchemaVersion;
      storage_->tsdf_.field_instance_id = field_instance_id;
      storage_->esdf_.field_instance_id = field_instance_id;
      storage_->tsdf_.product_sequence = m.sequence;
      storage_->esdf_.product_sequence = m.sequence;
      storage_->tsdf_.product_stamp = stamp;
      storage_->esdf_.product_stamp = stamp;
      storage_->tsdf_.source_view = 0u;
      storage_->tsdf_.tsdf_normalized = m.tsdf_normalized;
      storage_->tsdf_.truncation_distance_m = truncation_distance_m;
      storage_->tsdf_.mask_applied = m.robot_mask_applied;
      storage_->tsdf_.robot_model_version = m.robot_model_version;
      storage_->tsdf_.mask_configuration_version = m.mask_configuration_version;
      storage_->esdf_.source_tsdf_sequence = m.sequence;
      storage_->esdf_.cache_generation = cache_generation;
      storage_->esdf_.mask_applied = m.robot_mask_applied;
      storage_->esdf_.esdf_in_meters = m.esdf_in_meters;

      populateProvenance(m, stamp, &storage_->tsdf_.provenance);
      storage_->esdf_.provenance = storage_->tsdf_.provenance;
      for (std::size_t i = 0u; i < storage_->count_; ++i) {
        storage_->tsdf_.tsdf_values[i] = snapshot.tsdf(i);
        storage_->tsdf_.weights[i] = snapshot.weight(i);
        storage_->tsdf_.flags[i] = snapshot.tsdfFlags(i);
        storage_->esdf_.distances_m[i] = snapshot.esdf(i);
        storage_->esdf_.flags[i] = snapshot.esdfFlags(i);
      }
    }

    void commit()
    {
      requireActive();
      if (!validProductPair(storage_->tsdf_, storage_->esdf_, storage_->count_)) {
        throw std::invalid_argument("ROS product failed commit validation");
      }
      storage_->state_ = State::kCommitted;
      active_ = false;
      storage_ = 0;
    }

    void discard()
    {
      if (active_ && storage_ != 0) {
        storage_->state_ = State::kWritable;
        active_ = false;
        storage_ = 0;
      }
    }

  private:
    friend class OwnedProductStorage;
    explicit WriteSession(OwnedProductStorage * storage) : storage_(storage), active_(true) {}

    void requireActive() const
    {
      if (!active_ || storage_ == 0) {
        throw std::logic_error("Write session is no longer active");
      }
    }

    static builtin_interfaces::msg::Time toTime(std::uint64_t nanoseconds)
    {
      builtin_interfaces::msg::Time result;
      result.sec = static_cast<std::int32_t>(nanoseconds / 1000000000ull);
      result.nanosec = static_cast<std::uint32_t>(nanoseconds % 1000000000ull);
      return result;
    }

    static void populateProvenance(
      const tsdf_esdf::FieldProductMetadata & m, const builtin_interfaces::msg::Time & stamp,
      tsdf_esdf_msgs::msg::CaptureProvenance * provenance)
    {
      provenance->provider_instance_id = m.provider_instance_id;
      provenance->rig_id = m.source_frame_id;
      provenance->capture_sequence = m.sequence;
      provenance->capture_sequence_epoch = m.capture_sequence_epoch;
      provenance->capture_stamp = stamp;
      provenance->first_source_stamp = stamp;
      provenance->last_source_stamp = stamp;
      provenance->tf_snapshot_sequence = m.tf_snapshot_sequence;
      provenance->joint_state_sequence = m.mask_joint_state_sequence;
      provenance->calibration_generation = m.camera_calibration_version;
      provenance->time_domain = "nanoseconds";
      provenance->mask_applied = m.robot_mask_applied;
      provenance->robot_model_version = m.robot_model_version;
      provenance->mask_configuration_version = m.mask_configuration_version;
      provenance->joint_state_stamp = toTime(m.mask_joint_state_timestamp_nanoseconds);
      provenance->mask_generated_stamp = toTime(m.mask_generated_timestamp_nanoseconds);
      provenance->mask_sequence = m.mask_sequence;
      if (!m.camera_timestamps_nanoseconds.empty()) {
        provenance->first_source_stamp = toTime(m.camera_timestamps_nanoseconds.front());
        provenance->last_source_stamp = toTime(m.camera_timestamps_nanoseconds.back());
      }
    }

    OwnedProductStorage * storage_;
    bool active_;
  };

  OwnedProductStorage() : count_(0u), state_(State::kUnprepared) {}

  void prepare(const tsdf_esdf::Grid & grid)
  {
    if (
      grid.nx() <= 0 || grid.ny() <= 0 || grid.nz() <= 0 ||
      static_cast<std::size_t>(grid.nx()) > limits::kMaxDimension ||
      static_cast<std::size_t>(grid.ny()) > limits::kMaxDimension ||
      static_cast<std::size_t>(grid.nz()) > limits::kMaxDimension) {
      throw std::invalid_argument("Grid dimensions exceed ROS limits");
    }
    const std::size_t count = grid.voxelCount();
    if (count == 0u || count > limits::kMaxVoxels) {
      throw std::invalid_argument("Grid voxel count exceeds ROS limits");
    }

    if (state_ == State::kWriting) {
      throw std::logic_error("Cannot prepare storage during a write session");
    }
    tsdf_ = tsdf_esdf_msgs::msg::TsdfProduct();
    esdf_ = tsdf_esdf_msgs::msg::EsdfProduct();
    tsdf_.tsdf_values.resize(count);
    tsdf_.weights.resize(count);
    tsdf_.flags.resize(count);
    esdf_.distances_m.resize(count);
    esdf_.flags.resize(count);
    count_ = count;
    state_ = State::kWritable;
    if (!tsdfView().validFor(count_) || !esdfView().validFor(count_)) {
      state_ = State::kUnprepared;
      throw std::runtime_error("ROS product storage failed validation");
    }
  }

  bool prepared() const { return state_ != State::kUnprepared; }
  bool committed() const { return state_ == State::kCommitted; }
  std::size_t size() const { return count_; }

  const tsdf_esdf_msgs::msg::TsdfProduct & tsdf() const { return tsdf_; }
  const tsdf_esdf_msgs::msg::EsdfProduct & esdf() const { return esdf_; }

  WriteSession beginWrite()
  {
    if (state_ != State::kWritable) {
      throw std::logic_error("Storage is not available for writing");
    }
    state_ = State::kWriting;
    return WriteSession(this);
  }

private:
  tsdf_esdf::MutableTsdfProductView tsdfView()
  {
    return {
      {tsdf_.tsdf_values.empty() ? static_cast<float *>(0) : &tsdf_.tsdf_values[0],
       tsdf_.tsdf_values.size(), tsdf_.tsdf_values.capacity()},
      {tsdf_.weights.empty() ? static_cast<std::uint16_t *>(0) : &tsdf_.weights[0],
       tsdf_.weights.size(), tsdf_.weights.capacity()},
      {tsdf_.flags.empty() ? static_cast<std::uint8_t *>(0) : &tsdf_.flags[0], tsdf_.flags.size(),
       tsdf_.flags.capacity()}};
  }

  tsdf_esdf::MutableEsdfProductView esdfView()
  {
    return {
      {esdf_.distances_m.empty() ? static_cast<float *>(0) : &esdf_.distances_m[0],
       esdf_.distances_m.size(), esdf_.distances_m.capacity()},
      {esdf_.flags.empty() ? static_cast<std::uint8_t *>(0) : &esdf_.flags[0], esdf_.flags.size(),
       esdf_.flags.capacity()}};
  }

  std::size_t count_;
  State state_;
  tsdf_esdf_msgs::msg::TsdfProduct tsdf_;
  tsdf_esdf_msgs::msg::EsdfProduct esdf_;
};

inline void populateGridMetadata(
  const tsdf_esdf::Grid & grid, tsdf_esdf_msgs::msg::GridMetadata * metadata)
{
  if (metadata == 0) {
    throw std::invalid_argument("Grid metadata destination is null");
  }
  if (grid.frameId().empty() || grid.frameId().size() > 128u) {
    throw std::invalid_argument("Grid frame ID is invalid");
  }
  metadata->schema_version = limits::kSchemaVersion;
  metadata->nx = static_cast<std::uint32_t>(grid.nx());
  metadata->ny = static_cast<std::uint32_t>(grid.ny());
  metadata->nz = static_cast<std::uint32_t>(grid.nz());
  metadata->voxel_size_m = grid.voxelSize();
  metadata->origin_m.x = grid.origin().x();
  metadata->origin_m.y = grid.origin().y();
  metadata->origin_m.z = grid.origin().z();
  metadata->frame_id = grid.frameId();
  metadata->flag_layout_version = limits::kFlagLayoutVersion;
}

}  // namespace tsdf_esdf_ros

#endif
