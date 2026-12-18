// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_SYNTHETIC_DEPTH_GENERATOR_HPP
#define TSDF_ESDF_SYNTHETIC_DEPTH_GENERATOR_HPP

#include <cstdint>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>
#include <tsdf_esdf/synthetic/scene.hpp>

namespace tsdf_esdf
{
namespace synthetic
{

class DepthGenerator
{
public:
  DepthGenerator(
    const CameraModel & camera, const SyntheticScene & scene, float depth_scale_m, float near_m,
    float far_m, std::uint16_t invalid_value = 0);

  DepthImage generate() const;

private:
  const CameraModel & camera_;
  const SyntheticScene & scene_;
  float depth_scale_m_;
  float near_m_;
  float far_m_;
  std::uint16_t invalid_value_;
};

}  // namespace synthetic
}  // namespace tsdf_esdf

#endif
