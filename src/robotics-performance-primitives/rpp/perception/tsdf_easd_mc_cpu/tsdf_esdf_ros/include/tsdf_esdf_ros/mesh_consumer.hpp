// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_MESH_CONSUMER_HPP
#define TSDF_ESDF_ROS_MESH_CONSUMER_HPP

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <tsdf_esdf/surface/surface.hpp>
#include <tsdf_esdf_msgs/msg/mesh_product.hpp>
#include <tsdf_esdf_ros/product_validation.hpp>
#include <vector>

namespace tsdf_esdf_ros
{

namespace mesh_limits
{
static const std::uint32_t kSchemaVersion = 1u;
static const std::size_t kMaxPayloadBytes = 268435456u;
static const std::uint8_t kColorModeNone = 0u;
static const std::uint8_t kColorModeRgba = 1u;
static const std::uint8_t kColorStatusUnavailable = 0u;
static const std::uint8_t kColorStatusPartial = 1u;
static const std::uint8_t kColorStatusComplete = 2u;
}  // namespace mesh_limits

inline bool sameCaptureKey(
  const tsdf_esdf_msgs::msg::CaptureProvenance & a,
  const tsdf_esdf_msgs::msg::CaptureProvenance & b)
{
  return a.provider_instance_id == b.provider_instance_id && a.rig_id == b.rig_id &&
         a.capture_sequence == b.capture_sequence &&
         a.capture_sequence_epoch == b.capture_sequence_epoch &&
         a.capture_stamp.sec == b.capture_stamp.sec &&
         a.capture_stamp.nanosec == b.capture_stamp.nanosec &&
         a.calibration_generation == b.calibration_generation && a.time_domain == b.time_domain;
}

inline std::size_t meshPayloadBytes(const tsdf_esdf_msgs::msg::MeshProduct & mesh)
{
  return mesh.vertices_xyz.size() * sizeof(float) + mesh.normals_xyz.size() * sizeof(float) +
         mesh.scalar_values.size() * sizeof(float) + mesh.colors_rgba.size();
}

inline bool validMeshProduct(const tsdf_esdf_msgs::msg::MeshProduct & mesh);

inline void populateMeshFromSurface(
  const tsdf_esdf::Surface & surface, const tsdf_esdf_msgs::msg::TsdfProduct & source,
  tsdf_esdf_msgs::msg::MeshProduct * mesh)
{
  if (mesh == 0 || surface.vertexCount() == 0u || surface.vertexCount() % 3u != 0u) {
    throw std::invalid_argument("surface is not a complete triangle soup");
  }
  mesh->schema_version = mesh_limits::kSchemaVersion;
  mesh->field_instance_id = source.field_instance_id;
  mesh->grid = source.grid;
  mesh->provenance = source.provenance;
  mesh->product_sequence = source.product_sequence;
  mesh->product_stamp = source.product_stamp;
  mesh->source_tsdf_sequence = source.product_sequence;
  mesh->source_esdf_sequence = 0u;
  mesh->color_mode = mesh_limits::kColorModeNone;
  mesh->color_status = mesh_limits::kColorStatusUnavailable;
  mesh->color_calibration_generation = 0u;
  mesh->colored_vertex_count = 0u;
  mesh->vertices_xyz.resize(surface.vertexCount() * 3u);
  mesh->normals_xyz.resize(surface.vertexCount() * 3u);
  mesh->scalar_values.resize(surface.vertexCount());
  mesh->colors_rgba.clear();
  for (std::size_t i = 0u; i < surface.vertexCount(); ++i) {
    mesh->vertices_xyz[3u * i + 0u] = surface.vertices()[i].x();
    mesh->vertices_xyz[3u * i + 1u] = surface.vertices()[i].y();
    mesh->vertices_xyz[3u * i + 2u] = surface.vertices()[i].z();
    mesh->normals_xyz[3u * i + 0u] = surface.normals()[i].x();
    mesh->normals_xyz[3u * i + 1u] = surface.normals()[i].y();
    mesh->normals_xyz[3u * i + 2u] = surface.normals()[i].z();
    mesh->scalar_values[i] = surface.scalarValues()[i];
  }
  mesh->payload_bytes = meshPayloadBytes(*mesh);
  if (!validMeshProduct(*mesh)) throw std::invalid_argument("generated mesh is invalid");
}

inline bool validMeshProduct(const tsdf_esdf_msgs::msg::MeshProduct & mesh)
{
  if (
    mesh.schema_version != mesh_limits::kSchemaVersion || !validGrid(mesh.grid) ||
    mesh.field_instance_id.empty() || mesh.product_sequence == 0u ||
    mesh.source_tsdf_sequence == 0u || mesh.product_sequence != mesh.source_tsdf_sequence ||
    mesh.vertices_xyz.empty() || mesh.vertices_xyz.size() % 9u != 0u ||
    mesh.normals_xyz.size() != mesh.vertices_xyz.size() ||
    (!mesh.scalar_values.empty() && mesh.scalar_values.size() != mesh.vertices_xyz.size() / 3u) ||
    mesh.color_mode > mesh_limits::kColorModeRgba ||
    meshPayloadBytes(mesh) > mesh_limits::kMaxPayloadBytes) {
    return false;
  }
  if (mesh.color_mode == mesh_limits::kColorModeNone) {
    if (
      !mesh.colors_rgba.empty() || mesh.colored_vertex_count != 0u ||
      mesh.color_status != mesh_limits::kColorStatusUnavailable)
      return false;
  } else if (
    mesh.colors_rgba.size() != mesh.vertices_xyz.size() / 3u * 4u ||
    mesh.colored_vertex_count > mesh.vertices_xyz.size() / 3u ||
    (mesh.color_status == mesh_limits::kColorStatusComplete &&
     mesh.colored_vertex_count != mesh.vertices_xyz.size() / 3u)) {
    return false;
  }
  for (std::size_t i = 0u; i < mesh.vertices_xyz.size(); ++i) {
    if (!std::isfinite(mesh.vertices_xyz[i]) || !std::isfinite(mesh.normals_xyz[i])) return false;
  }
  return mesh.payload_bytes == meshPayloadBytes(mesh);
}

inline std::shared_ptr<const tsdf_esdf_msgs::msg::MeshProduct> copyMeshProduct(
  const tsdf_esdf_msgs::msg::MeshProduct & input)
{
  if (!validMeshProduct(input)) throw std::invalid_argument("invalid mesh product");
  return std::shared_ptr<const tsdf_esdf_msgs::msg::MeshProduct>(
    new tsdf_esdf_msgs::msg::MeshProduct(input));
}

class MeshConsumerStore
{
public:
  MeshConsumerStore() : active_(), accepted_count_(0u), rejected_count_(0u), last_rejection_() {}

  bool replace(const tsdf_esdf_msgs::msg::MeshProduct & mesh)
  {
    std::shared_ptr<const tsdf_esdf_msgs::msg::MeshProduct> candidate;
    try {
      candidate = copyMeshProduct(mesh);
    } catch (const std::exception & error) {
      ++rejected_count_;
      last_rejection_ = error.what();
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const std::shared_ptr<const tsdf_esdf_msgs::msg::MeshProduct> current =
      std::atomic_load(&active_);
    if (
      current && current->field_instance_id == candidate->field_instance_id &&
      candidate->product_sequence <= current->product_sequence) {
      ++rejected_count_;
      last_rejection_ = "stale or duplicate mesh product";
      return false;
    }
    std::atomic_store(&active_, candidate);
    ++accepted_count_;
    return true;
  }

  std::shared_ptr<const tsdf_esdf_msgs::msg::MeshProduct> acquire() const
  {
    return std::atomic_load(&active_);
  }
  std::uint64_t acceptedCount() const { return accepted_count_; }
  std::uint64_t rejectedCount() const { return rejected_count_; }
  const std::string & lastRejection() const { return last_rejection_; }

private:
  mutable std::mutex mutex_;
  std::shared_ptr<const tsdf_esdf_msgs::msg::MeshProduct> active_;
  std::uint64_t accepted_count_;
  std::uint64_t rejected_count_;
  std::string last_rejection_;
};

}  // namespace tsdf_esdf_ros

#endif
