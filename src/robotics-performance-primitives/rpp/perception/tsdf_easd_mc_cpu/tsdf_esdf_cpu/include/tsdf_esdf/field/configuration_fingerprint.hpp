// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_FIELD_CONFIGURATION_FINGERPRINT_HPP
#define TSDF_ESDF_FIELD_CONFIGURATION_FINGERPRINT_HPP

#include <cstdint>
#include <string>
#include <tsdf_esdf/esdf/esdf_seed_policy.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>
#include <vector>

namespace tsdf_esdf
{

struct ConfigurationFingerprintInput
{
  explicit ConfigurationFingerprintInput(const Grid & grid_value) : grid(grid_value) {}

  Grid grid;
  float tsdf_truncation_distance_m = 0.0f;
  float esdf_surface_threshold = 0.0f;
  EsdfSeedPolicy esdf_seed_policy = EsdfSeedPolicy::ThresholdOnly;
  std::vector<CameraModel> cameras;
  std::vector<DepthImage> depth_formats;
  std::uint64_t camera_calibration_version = 0u;
  std::uint64_t robot_model_version = 0u;
  float robot_mask_padding_m = 0.0f;
  std::uint64_t robot_mask_configuration_version = 0u;
};

// Deterministic identity for a complete field-processing configuration. The
// fingerprint is a contract value, not a cryptographic security hash.
std::uint64_t configurationFingerprint(const ConfigurationFingerprintInput & configuration);

std::uint64_t gridConfigurationFingerprint(const Grid & grid);

}  // namespace tsdf_esdf

#endif
