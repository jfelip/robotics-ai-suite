// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_TSDF_INTEGRATOR_REFERENCE_HPP
#define TSDF_ESDF_TSDF_INTEGRATOR_REFERENCE_HPP

#include <cstddef>
#include <cstdint>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>

namespace tsdf_esdf
{

struct TsdfIntegrationStats
{
  std::size_t projected_voxels;
  std::size_t valid_depth_samples;
  std::size_t updated_voxels;

  TsdfIntegrationStats() : projected_voxels(0), valid_depth_samples(0), updated_voxels(0) {}
};

class TsdfIntegratorReference
{
public:
  TsdfIntegratorReference(float truncation_distance_m, std::uint16_t maximum_weight = 65535u);

  float truncationDistance() const { return truncation_distance_m_; }
  std::uint16_t maximumWeight() const { return maximum_weight_; }
  TsdfIntegrationStats integrate(
    const DepthImage & depth, const CameraModel & camera, TsdfVolume * volume) const;

private:
  float truncation_distance_m_;
  std::uint16_t maximum_weight_;
};

}  // namespace tsdf_esdf

#endif
