// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_TSDF_TSDF_INTEGRATOR_SIMD_HPP
#define TSDF_ESDF_TSDF_TSDF_INTEGRATOR_SIMD_HPP

#include <cstdint>
#include <tsdf_esdf/tsdf/tsdf_integrator_cached.hpp>

namespace tsdf_esdf
{

// Cached TSDF fusion with SIMD acceleration for the independent sample
// arithmetic. Projection metadata, validity branches, and weighted stores
// retain scalar handling so the result remains bitwise-compatible in state.
class TsdfIntegratorSimd
{
public:
  TsdfIntegratorSimd(float truncation_distance_m, std::uint16_t maximum_weight = 65535u);

  float truncationDistance() const { return truncation_distance_m_; }
  std::uint16_t maximumWeight() const { return maximum_weight_; }
  TsdfIntegrationStats integrate(
    const DepthImage & depth, const TsdfCameraCache & cache, TsdfVolume * volume) const;
  TsdfIntegrationStats integrate(
    const DepthImage & depth, const CameraModel & camera, const TsdfCameraCache & cache,
    TsdfVolume * volume) const;

private:
  float truncation_distance_m_;
  std::uint16_t maximum_weight_;
};

}  // namespace tsdf_esdf

#endif
