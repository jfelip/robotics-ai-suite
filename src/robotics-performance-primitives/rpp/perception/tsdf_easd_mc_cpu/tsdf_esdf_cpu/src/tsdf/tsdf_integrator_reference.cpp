// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_reference.hpp>

namespace tsdf_esdf
{

TsdfIntegratorReference::TsdfIntegratorReference(
  float truncation_distance_m, std::uint16_t maximum_weight)
: truncation_distance_m_(truncation_distance_m), maximum_weight_(maximum_weight)
{
  if (
    !std::isfinite(truncation_distance_m) || !(truncation_distance_m > 0.0f) ||
    maximum_weight == 0u) {
    throw std::invalid_argument("Invalid TSDF truncation distance or maximum weight");
  }
}

TsdfIntegrationStats TsdfIntegratorReference::integrate(
  const DepthImage & depth, const CameraModel & camera, TsdfVolume * volume) const
{
  if (volume == NULL) {
    throw std::invalid_argument("TSDF volume must not be null");
  }
  if (depth.width() != camera.width() || depth.height() != camera.height()) {
    throw std::invalid_argument("Depth image and camera dimensions must match");
  }
  const Grid & grid = volume->grid();
  camera.validateForGrid(grid.frameId());
  if (depth.frameId().empty() || depth.frameId() != camera.opticalFrameId()) {
    throw std::invalid_argument("Depth image frame must match camera optical frame");
  }

  TsdfIntegrationStats stats;
  for (int z = 0; z < grid.nz(); ++z) {
    for (int y = 0; y < grid.ny(); ++y) {
      for (int x = 0; x < grid.nx(); ++x) {
        const std::size_t index = grid.index(x, y, z);
        if (VoxelFlags::has(volume->flags(index), VoxelFlags::RobotMask)) {
          continue;
        }
        const Eigen::Vector3f point_base = grid.voxelCenter(x, y, z);
        Eigen::Vector2f pixel;
        float voxel_depth_m = 0.0f;
        if (!camera.projectBasePoint(point_base, &pixel, &voxel_depth_m)) {
          continue;
        }
        ++stats.projected_voxels;
        const int u = static_cast<int>(std::floor(pixel.x()));
        const int v = static_cast<int>(std::floor(pixel.y()));
        if (!depth.valid(u, v)) {
          continue;
        }
        ++stats.valid_depth_samples;
        const float signed_distance_m = depth.depthMeters(u, v) - voxel_depth_m;
        // A depth sample only provides evidence through the measured surface
        // and across the truncation band.  Voxels farther behind the first hit
        // are occluded, so leave them unknown for this camera.
        if (signed_distance_m < -truncation_distance_m_) {
          continue;
        }
        const float sample =
          std::max(-1.0f, std::min(1.0f, signed_distance_m / truncation_distance_m_));
        const std::uint16_t old_weight = volume->weight(index);
        const std::uint16_t new_weight = old_weight < maximum_weight_
                                           ? static_cast<std::uint16_t>(old_weight + 1u)
                                           : maximum_weight_;
        const float old_tsdf = volume->tsdf(index);
        const float denominator = static_cast<float>(new_weight);
        const float old_contribution =
          old_weight == 0u ? 0.0f : static_cast<float>(new_weight - 1u) * old_tsdf;
        volume->tsdfData()[index] = (old_contribution + sample) / denominator;
        volume->weightData()[index] = new_weight;
        volume->flagsData()[index] = VoxelFlags::Observed;
        ++stats.updated_voxels;
      }
    }
  }
  return stats;
}

}  // namespace tsdf_esdf
