// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_ESDF_CONSUMER_HPP
#define TSDF_ESDF_ROS_ESDF_CONSUMER_HPP

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <tsdf_esdf/esdf/esdf_field_query.hpp>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <tsdf_esdf_msgs/srv/query_esdf.hpp>
#include <tsdf_esdf_ros/product_validation.hpp>

namespace tsdf_esdf_ros
{

struct ActiveEsdfProduct
{
  std::shared_ptr<const tsdf_esdf::EsdfFieldGeneration> generation;
  std::string field_instance_id;
  builtin_interfaces::msg::Time stamp;
  std::uint64_t product_sequence;
  std::uint64_t configuration_id;
  std::uint64_t cache_generation;
  std::uint64_t capture_sequence_epoch;
};

inline std::shared_ptr<const ActiveEsdfProduct> convertEsdfProduct(
  const tsdf_esdf_msgs::msg::EsdfProduct & product)
{
  std::size_t count = 0u;
  if (
    !validGrid(product.grid) || !checkedVoxelCount(product.grid, &count) ||
    !validEsdfArrays(product, count) || product.grid.configuration_id == 0u ||
    product.cache_generation != product.grid.cache_generation) {
    throw std::invalid_argument("invalid ESDF product");
  }
  tsdf_esdf::EsdfFieldMetadata metadata;
  metadata.nx = static_cast<int>(product.grid.nx);
  metadata.ny = static_cast<int>(product.grid.ny);
  metadata.nz = static_cast<int>(product.grid.nz);
  metadata.voxel_size_m = product.grid.voxel_size_m;
  metadata.origin_m.x = product.grid.origin_m.x;
  metadata.origin_m.y = product.grid.origin_m.y;
  metadata.origin_m.z = product.grid.origin_m.z;
  metadata.frame_id = product.grid.frame_id;
  metadata.field_version = product.product_sequence;
  metadata.flag_layout_version = product.grid.flag_layout_version;
  metadata.interpolation_policy_version = tsdf_esdf::EsdfFieldMetadata::kInterpolationPolicyVersion;
  metadata.sign_convention_version = tsdf_esdf::EsdfFieldMetadata::kSignConventionVersion;
  std::shared_ptr<const tsdf_esdf::EsdfFieldGeneration> generation(
    new tsdf_esdf::EsdfFieldGeneration(
      metadata, &product.distances_m[0], &product.flags[0], count));
  std::shared_ptr<ActiveEsdfProduct> active(new ActiveEsdfProduct());
  active->generation = generation;
  active->field_instance_id = product.field_instance_id;
  active->stamp = product.product_stamp;
  active->product_sequence = product.product_sequence;
  active->configuration_id = product.grid.configuration_id;
  active->cache_generation = product.grid.cache_generation;
  active->capture_sequence_epoch = product.provenance.capture_sequence_epoch;
  return active;
}

class EsdfGenerationStore
{
public:
  EsdfGenerationStore()
  : active_(),
    expected_configuration_id_(0u),
    accepted_count_(0u),
    rejected_count_(0u),
    last_rejection_()
  {
  }

  void setExpectedConfiguration(std::uint64_t configuration_id)
  {
    expected_configuration_id_ = configuration_id;
  }

  bool replace(const tsdf_esdf_msgs::msg::EsdfProduct & product)
  {
    std::shared_ptr<const ActiveEsdfProduct> candidate;
    try {
      candidate = convertEsdfProduct(product);
    } catch (const std::exception & error) {
      return reject(error.what());
    }
    if (
      expected_configuration_id_ != 0u &&
      candidate->configuration_id != expected_configuration_id_) {
      return reject("configuration mismatch");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const std::shared_ptr<const ActiveEsdfProduct> current = std::atomic_load(&active_);
    if (current && current->field_instance_id == candidate->field_instance_id) {
      if (
        candidate->capture_sequence_epoch != 0u && current->capture_sequence_epoch != 0u &&
        candidate->capture_sequence_epoch < current->capture_sequence_epoch) {
        return reject("stale ESDF provider epoch");
      }
      if (
        candidate->capture_sequence_epoch == current->capture_sequence_epoch &&
        candidate->product_sequence <= current->product_sequence) {
        return reject("stale or duplicate ESDF product");
      }
    }
    std::atomic_store(&active_, candidate);
    ++accepted_count_;
    return true;
  }

  std::shared_ptr<const ActiveEsdfProduct> acquire() const { return std::atomic_load(&active_); }

  std::uint64_t acceptedCount() const { return accepted_count_.load(); }
  std::uint64_t rejectedCount() const { return rejected_count_.load(); }
  std::string lastRejection() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_rejection_;
  }

private:
  bool reject(const std::string & reason)
  {
    ++rejected_count_;
    last_rejection_ = reason;
    return false;
  }

  mutable std::mutex mutex_;
  std::shared_ptr<const ActiveEsdfProduct> active_;
  std::uint64_t expected_configuration_id_;
  std::atomic<std::uint64_t> accepted_count_;
  std::atomic<std::uint64_t> rejected_count_;
  std::string last_rejection_;
};

class EsdfConsumer
{
public:
  explicit EsdfConsumer(EsdfGenerationStore * store) : store_(store)
  {
    if (store_ == 0) {
      throw std::invalid_argument("ESDF consumer requires a generation store");
    }
  }

  void query(
    const tsdf_esdf_msgs::srv::QueryEsdf::Request & request,
    tsdf_esdf_msgs::srv::QueryEsdf::Response * response) const
  {
    if (response == 0) {
      throw std::invalid_argument("ESDF query response is null");
    }
    *response = tsdf_esdf_msgs::srv::QueryEsdf::Response();
    const std::shared_ptr<const ActiveEsdfProduct> active = store_->acquire();
    if (!active) {
      response->status = tsdf_esdf::EsdfQueryInvalidInput;
      response->message = "no active ESDF product";
      return;
    }
    response->product_sequence = active->product_sequence;
    response->product_stamp = active->stamp;
    response->configuration_id = active->configuration_id;
    response->cache_generation = active->cache_generation;
    response->frame_id = active->generation->metadata().frame_id;
    if (request.frame_id != response->frame_id) {
      response->status = tsdf_esdf::EsdfQueryInvalidInput;
      response->message = "query frame does not match active ESDF";
      return;
    }
    if (
      request.requested_product_sequence != 0u &&
      request.requested_product_sequence != active->product_sequence) {
      response->status = tsdf_esdf::EsdfQueryInvalidInput;
      response->message = "requested product sequence is not active";
      return;
    }
    if (
      request.requested_configuration_id != 0u &&
      request.requested_configuration_id != active->configuration_id) {
      response->status = tsdf_esdf::EsdfQueryInvalidInput;
      response->message = "requested configuration does not match active ESDF";
      return;
    }
    tsdf_esdf::EsdfFieldQuery field_query(active->generation);
    const tsdf_esdf::EsdfQueryResult result = field_query.query({request.x, request.y, request.z});
    response->accepted = result.valid();
    response->status = result.status;
    response->distance_m = result.distance_m;
    response->gradient_m_inv.x = result.gradient_m_inv.x;
    response->gradient_m_inv.y = result.gradient_m_inv.y;
    response->gradient_m_inv.z = result.gradient_m_inv.z;
    response->message = result.valid() ? "valid ESDF query" : "ESDF query invalid";
  }

private:
  EsdfGenerationStore * store_;
};

}  // namespace tsdf_esdf_ros

#endif
