// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <stdexcept>
#include <tsdf_esdf/field/configuration_fingerprint.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>

namespace tsdf_esdf
{
namespace
{

bool sameGrid(const Grid & left, const Grid & right)
{
  const Eigen::Vector3f delta = left.origin() - right.origin();
  return left.nx() == right.nx() && left.ny() == right.ny() && left.nz() == right.nz() &&
         left.frameId() == right.frameId() &&
         std::fabs(left.voxelSize() - right.voxelSize()) <= 1e-7f && delta.squaredNorm() <= 1e-14f;
}

std::uint64_t version(const Grid & grid) { return gridConfigurationFingerprint(grid); }

FieldProductMetadata defaultMetadata(
  const Grid & grid, std::size_t count, std::size_t surface_vertices, std::size_t surface_triangles)
{
  FieldProductMetadata metadata;
  metadata.source_frame_id = "unknown";
  metadata.grid_frame_id = grid.frameId();
  metadata.configuration_version = version(grid);
  metadata.nx = grid.nx();
  metadata.ny = grid.ny();
  metadata.nz = grid.nz();
  metadata.voxel_size_m = grid.voxelSize();
  for (int component = 0; component < 3; ++component) {
    metadata.origin_m[static_cast<std::size_t>(component)] = grid.origin()[component];
  }
  metadata.tsdf_count = count;
  metadata.weight_count = count;
  metadata.tsdf_flags_count = count;
  metadata.esdf_count = count;
  metadata.esdf_flags_count = count;
  metadata.surface_vertex_count = surface_vertices;
  metadata.surface_triangle_count = surface_triangles;
  return metadata;
}

void validateMetadata(
  const FieldProductMetadata & metadata, const Grid & grid, std::size_t count,
  std::size_t surface_vertices, std::size_t surface_triangles)
{
  if (metadata.schema_version != FieldProductMetadata::kSchemaVersion) {
    throw std::invalid_argument("unsupported field product schema version");
  }
  if (metadata.configuration_version != version(grid)) {
    throw std::invalid_argument("field product grid configuration mismatch");
  }
  if (metadata.source_frame_id.empty() || metadata.grid_frame_id.empty()) {
    throw std::invalid_argument("field product frame IDs must not be empty");
  }
  if (
    !metadata.robot_mask_applied &&
    (metadata.mask_configuration_version != 0u ||
     metadata.mask_joint_state_timestamp_nanoseconds != 0u ||
     metadata.mask_joint_state_sequence != 0u ||
     metadata.mask_generated_timestamp_nanoseconds != 0u || metadata.mask_sequence != 0u)) {
    throw std::invalid_argument("disabled robot mask has provenance");
  }
  if (
    metadata.robot_mask_applied &&
    (metadata.robot_model_version == 0u || metadata.mask_configuration_version == 0u)) {
    throw std::invalid_argument("enabled robot mask provenance is incomplete");
  }
  const bool has_camera_frames = !metadata.camera_frame_ids.empty();
  if (
    has_camera_frames &&
    (metadata.camera_timestamps_nanoseconds.size() != metadata.camera_frame_ids.size() ||
     metadata.camera_sequences.size() != metadata.camera_frame_ids.size())) {
    throw std::invalid_argument("field product camera metadata size mismatch");
  }
  if (has_camera_frames) {
    for (const std::string & frame_id : metadata.camera_frame_ids) {
      if (frame_id.empty()) {
        throw std::invalid_argument("field product camera frame ID is empty");
      }
    }
  }
  if (metadata.grid_frame_id != grid.frameId()) {
    throw std::invalid_argument("field product grid frame mismatch");
  }
  if (
    metadata.nx <= 0 || metadata.ny <= 0 || metadata.nz <= 0 ||
    !std::isfinite(metadata.voxel_size_m) || metadata.voxel_size_m <= 0.0f) {
    throw std::invalid_argument("field product grid metadata is invalid");
  }
  for (const float origin : metadata.origin_m) {
    if (!std::isfinite(origin)) {
      throw std::invalid_argument("field product origin metadata is invalid");
    }
  }
  if (
    metadata.nx != grid.nx() || metadata.ny != grid.ny() || metadata.nz != grid.nz() ||
    std::fabs(metadata.voxel_size_m - grid.voxelSize()) > 1e-7f) {
    throw std::invalid_argument("field product grid metadata mismatch");
  }
  for (int component = 0; component < 3; ++component) {
    if (
      std::fabs(metadata.origin_m[static_cast<std::size_t>(component)] - grid.origin()[component]) >
      1e-7f) {
      throw std::invalid_argument("field product origin metadata mismatch");
    }
  }
  if (
    metadata.tsdf_count != count || metadata.weight_count != count ||
    metadata.tsdf_flags_count != count || metadata.esdf_count != count ||
    metadata.esdf_flags_count != count) {
    throw std::invalid_argument("field product array size mismatch");
  }
  if (
    metadata.surface_vertex_count != surface_vertices ||
    metadata.surface_triangle_count != surface_triangles ||
    surface_vertices != surface_triangles * 3u) {
    throw std::invalid_argument("field product surface size mismatch");
  }
  if (
    !metadata.tsdf_normalized || !metadata.esdf_in_meters ||
    metadata.flag_layout_version != FieldProductMetadata::kFlagLayoutVersion) {
    throw std::invalid_argument("field product units or flags mismatch");
  }
}

void appendVector3(const std::vector<Eigen::Vector3f> & vectors, std::vector<float> * output)
{
  output->reserve(vectors.size() * 3u);
  for (const Eigen::Vector3f & vector : vectors) {
    output->push_back(vector.x());
    output->push_back(vector.y());
    output->push_back(vector.z());
  }
}

}  // namespace

FieldSnapshot::FieldSnapshot(
  const TsdfVolume & tsdf, const EsdfVolume & esdf, const Surface & surface)
: FieldSnapshot(
    tsdf, esdf, surface,
    defaultMetadata(tsdf.grid(), tsdf.size(), surface.vertexCount(), surface.triangleCount()))
{
}

FieldSnapshot::FieldSnapshot(
  const TsdfVolume & tsdf, const EsdfVolume & esdf, const Surface & surface,
  const FieldProductMetadata & metadata)
: grid_(tsdf.grid()),
  configuration_version_(version(tsdf.grid())),
  tsdf_(tsdf.tsdfData(), tsdf.tsdfData() + tsdf.size()),
  weights_(tsdf.weightData(), tsdf.weightData() + tsdf.size()),
  tsdf_flags_(tsdf.flagsData(), tsdf.flagsData() + tsdf.size()),
  esdf_(esdf.esdfData(), esdf.esdfData() + esdf.size()),
  esdf_flags_(esdf.flagsData(), esdf.flagsData() + esdf.size()),
  metadata_(metadata)
{
  if (!sameGrid(tsdf.grid(), esdf.grid())) {
    throw std::invalid_argument("snapshot fields must use the same grid");
  }
  if (
    surface.vertexCount() != surface.normals().size() ||
    surface.vertexCount() != surface.scalarValues().size()) {
    throw std::invalid_argument("surface arrays must have matching sizes");
  }
  validateMetadata(
    metadata_, tsdf.grid(), tsdf.size(), surface.vertexCount(), surface.triangleCount());
  appendVector3(surface.vertices(), &surface_vertices_xyz_);
  appendVector3(surface.normals(), &surface_normals_xyz_);
  surface_scalar_values_ = surface.scalarValues();
}

}  // namespace tsdf_esdf
