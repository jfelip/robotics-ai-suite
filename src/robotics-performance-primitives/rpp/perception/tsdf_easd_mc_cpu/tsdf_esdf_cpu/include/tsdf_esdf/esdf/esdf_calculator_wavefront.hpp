// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ESDF_ESDF_CALCULATOR_WAVEFRONT_HPP
#define TSDF_ESDF_ESDF_ESDF_CALCULATOR_WAVEFRONT_HPP

#include <cstddef>
#include <tsdf_esdf/esdf/esdf_seed_policy.hpp>
#include <tsdf_esdf/field/esdf_volume.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>

namespace tsdf_esdf
{

struct EsdfWavefrontStats
{
  std::size_t seed_voxels;
  std::size_t propagated_voxels;
  std::size_t valid_voxels;
};

class EsdfCalculatorWavefront
{
public:
  explicit EsdfCalculatorWavefront(
    float surface_threshold = 0.0f,
    EsdfSeedPolicy seed_policy = EsdfSeedPolicy::ThresholdOrSignChange,
    std::size_t minimum_seed_neighbors = 0u);

  float surfaceThreshold() const { return surface_threshold_; }
  EsdfSeedPolicy seedPolicy() const { return seed_policy_; }
  std::size_t minimumSeedNeighbors() const { return minimum_seed_neighbors_; }

  EsdfWavefrontStats calculate(const TsdfVolume & tsdf, EsdfVolume * esdf) const;

private:
  float surface_threshold_;
  EsdfSeedPolicy seed_policy_;
  std::size_t minimum_seed_neighbors_;
};

}  // namespace tsdf_esdf

#endif
