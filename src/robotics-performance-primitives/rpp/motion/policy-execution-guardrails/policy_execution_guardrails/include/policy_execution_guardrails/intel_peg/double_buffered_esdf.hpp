// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <stdexcept>
#include <vector>

#include <Eigen/Core>

#include <tsdf_esdf/esdf/esdf_field_generation.hpp>
#include <tsdf_esdf/esdf/esdf_field_query.hpp>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>

namespace policy_execution_guardrails::intel_peg {

struct EsdfTransform {
  Eigen::Matrix3d rotation_solver_to_esdf{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d translation_solver_to_esdf{Eigen::Vector3d::Zero()};

  Eigen::Vector3d pointToEsdf(const Eigen::Vector3d &point) const {
    return rotation_solver_to_esdf * point + translation_solver_to_esdf;
  }

  Eigen::Vector3d gradientToSolver(const Eigen::Vector3d &gradient) const {
    return rotation_solver_to_esdf.transpose() * gradient;
  }
};

struct ActiveEsdfGeneration {
  std::shared_ptr<const tsdf_esdf::EsdfFieldGeneration> generation;
  std::string field_instance_id;
  std::uint64_t product_sequence{0u};
  EsdfTransform transform;
};

class DoubleBufferedEsdf final {
public:
  void SetExpectedConfiguration(std::uint64_t configuration_id) {
    expected_configuration_id_ = configuration_id;
  }

  void SetTransform(const EsdfTransform &transform) {
    std::lock_guard<std::mutex> lock(mutex_);
    transform_ = transform;
  }

  bool Replace(const tsdf_esdf_msgs::msg::EsdfProduct &product,
               std::string *rejection_reason = nullptr) {
    if (rejection_reason) {
      rejection_reason->clear();
    }
    const std::size_t count = VoxelCount(product);
    if (!IsWellFormed(product, count)) {
      return Reject(rejection_reason,
                    "invalid product dimensions, units, identity, sequence or configuration");
    }

    const tsdf_esdf::EsdfFieldMetadata metadata = Metadata(product);
    std::shared_ptr<const tsdf_esdf::EsdfFieldGeneration> generation;
    try {
      generation = std::make_shared<const tsdf_esdf::EsdfFieldGeneration>(
          metadata, &product.distances_m.front(), &product.flags.front(),
          count);
    } catch (const std::exception &error) {
      return Reject(rejection_reason,
                    std::string("invalid ESDF generation: ") + error.what());
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto current = std::atomic_load(&active_);
    if (current && current->field_instance_id == product.field_instance_id &&
        product.product_sequence <= current->product_sequence) {
      return Reject(rejection_reason,
                    "non-increasing sequence for field_instance_id=" +
                        product.field_instance_id + ": received=" +
                        std::to_string(product.product_sequence) + " active=" +
                        std::to_string(current->product_sequence));
    }
    std::shared_ptr<const ActiveEsdfGeneration> candidate =
        std::make_shared<ActiveEsdfGeneration>(ActiveEsdfGeneration{
            std::move(generation), product.field_instance_id,
            product.product_sequence, transform_});
    std::atomic_store(&active_, std::move(candidate));
    return true;
  }

  bool ReplaceRaw(const std::vector<float> &distances,
                  const std::vector<std::uint8_t> &flags, std::uint32_t nx,
                  std::uint32_t ny, std::uint32_t nz, float voxel_size,
                  const Eigen::Ref<const Eigen::Vector3d> &origin,
                  const std::string &frame_id,
                  const std::string &field_instance_id,
                  std::uint64_t product_sequence,
                  std::uint64_t configuration_id,
                  std::uint64_t cache_generation,
                  std::uint64_t flag_layout_version, bool esdf_in_meters) {
    tsdf_esdf_msgs::msg::EsdfProduct product;
    product.grid.nx = nx;
    product.grid.ny = ny;
    product.grid.nz = nz;
    product.grid.voxel_size_m = voxel_size;
    product.grid.origin_m.x = origin.x();
    product.grid.origin_m.y = origin.y();
    product.grid.origin_m.z = origin.z();
    product.grid.frame_id = frame_id;
    product.grid.configuration_id = configuration_id;
    product.grid.cache_generation = cache_generation;
    product.grid.flag_layout_version = flag_layout_version;
    product.grid.schema_version = 1u;
    product.grid.configuration_commit_sequence = 1u;
    product.schema_version = 1u;
    product.field_instance_id = field_instance_id;
    product.product_sequence = product_sequence;
    product.source_tsdf_sequence = product_sequence;
    product.cache_generation = cache_generation;
    product.esdf_in_meters = esdf_in_meters;
    product.distances_m.assign(distances.begin(), distances.end());
    product.flags.assign(flags.begin(), flags.end());
    return Replace(product);
  }

  std::shared_ptr<const ActiveEsdfGeneration> Acquire() const {
    return std::atomic_load(&active_);
  }

private:
  static bool Reject(std::string *rejection_reason, const std::string &reason) {
    if (rejection_reason) {
      *rejection_reason = reason;
    }
    return false;
  }

  static std::size_t VoxelCount(const tsdf_esdf_msgs::msg::EsdfProduct &product) {
    return static_cast<std::size_t>(product.grid.nx) *
           static_cast<std::size_t>(product.grid.ny) *
           static_cast<std::size_t>(product.grid.nz);
  }

  bool IsWellFormed(const tsdf_esdf_msgs::msg::EsdfProduct &product,
                    const std::size_t count) const {
    return product.grid.nx != 0u && product.grid.ny != 0u &&
           product.grid.nz != 0u && product.distances_m.size() == count &&
           product.flags.size() == count && product.esdf_in_meters &&
           product.product_sequence != 0u &&
           !product.field_instance_id.empty() &&
           (expected_configuration_id_ == 0u ||
            product.grid.configuration_id == expected_configuration_id_);
  }

  static tsdf_esdf::EsdfFieldMetadata
  Metadata(const tsdf_esdf_msgs::msg::EsdfProduct &product) {
    return tsdf_esdf::EsdfFieldMetadata{
        static_cast<int>(product.grid.nx), static_cast<int>(product.grid.ny),
        static_cast<int>(product.grid.nz), product.grid.voxel_size_m,
        {static_cast<float>(product.grid.origin_m.x),
         static_cast<float>(product.grid.origin_m.y),
         static_cast<float>(product.grid.origin_m.z)},
        product.grid.frame_id, product.product_sequence,
        product.grid.flag_layout_version,
        tsdf_esdf::EsdfFieldMetadata::kInterpolationPolicyVersion,
        tsdf_esdf::EsdfFieldMetadata::kSignConventionVersion};
  }

  mutable std::mutex mutex_;
  std::shared_ptr<const ActiveEsdfGeneration> active_;
  EsdfTransform transform_;
  std::uint64_t expected_configuration_id_{0u};
};

} // namespace policy_execution_guardrails::intel_peg