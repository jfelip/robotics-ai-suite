// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_SNAPSHOT_FIELD_SNAPSHOT_HPP
#define TSDF_ESDF_SNAPSHOT_FIELD_SNAPSHOT_HPP

#include <cstddef>
#include <cstdint>
#include <tsdf_esdf/field/esdf_volume.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/snapshot/field_product_metadata.hpp>
#include <tsdf_esdf/surface/surface.hpp>
#include <vector>

namespace tsdf_esdf
{

class FieldSnapshot
{
public:
  FieldSnapshot(const TsdfVolume & tsdf, const EsdfVolume & esdf, const Surface & surface);
  FieldSnapshot(
    const TsdfVolume & tsdf, const EsdfVolume & esdf, const Surface & surface,
    const FieldProductMetadata & metadata);

  const Grid & grid() const { return grid_; }
  std::uint64_t configurationVersion() const { return configuration_version_; }
  const FieldProductMetadata & metadata() const { return metadata_; }

  std::size_t voxelCount() const { return tsdf_.size(); }
  float tsdf(std::size_t index) const { return tsdf_[index]; }
  std::uint16_t weight(std::size_t index) const { return weights_[index]; }
  std::uint8_t tsdfFlags(std::size_t index) const { return tsdf_flags_[index]; }
  float esdf(std::size_t index) const { return esdf_[index]; }
  std::uint8_t esdfFlags(std::size_t index) const { return esdf_flags_[index]; }

  const std::vector<float> & surfaceVerticesXYZ() const { return surface_vertices_xyz_; }
  const std::vector<float> & surfaceNormalsXYZ() const { return surface_normals_xyz_; }
  const std::vector<float> & surfaceScalarValues() const { return surface_scalar_values_; }
  std::size_t surfaceVertexCount() const { return surface_vertices_xyz_.size() / 3u; }
  std::size_t surfaceTriangleCount() const { return surfaceVertexCount() / 3u; }

private:
  Grid grid_;
  std::uint64_t configuration_version_;
  std::vector<float> tsdf_;
  std::vector<std::uint16_t> weights_;
  std::vector<std::uint8_t> tsdf_flags_;
  std::vector<float> esdf_;
  std::vector<std::uint8_t> esdf_flags_;
  std::vector<float> surface_vertices_xyz_;
  std::vector<float> surface_normals_xyz_;
  std::vector<float> surface_scalar_values_;
  FieldProductMetadata metadata_;
};

}  // namespace tsdf_esdf

#endif
