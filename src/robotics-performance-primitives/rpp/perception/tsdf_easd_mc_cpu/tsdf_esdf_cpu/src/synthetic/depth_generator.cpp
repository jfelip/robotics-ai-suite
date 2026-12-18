// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <limits>
#include <stdexcept>
#include <tsdf_esdf/synthetic/depth_generator.hpp>

namespace tsdf_esdf
{
namespace synthetic
{

DepthGenerator::DepthGenerator(
  const CameraModel & camera, const SyntheticScene & scene, float depth_scale_m, float near_m,
  float far_m, std::uint16_t invalid_value)
: camera_(camera),
  scene_(scene),
  depth_scale_m_(depth_scale_m),
  near_m_(near_m),
  far_m_(far_m),
  invalid_value_(invalid_value)
{
  if (
    !std::isfinite(depth_scale_m) || !(depth_scale_m > 0.0f) || !std::isfinite(near_m) ||
    !std::isfinite(far_m) || near_m < 0.0f || !(far_m > near_m)) {
    throw std::invalid_argument("Invalid synthetic depth range or scale");
  }
}

DepthImage DepthGenerator::generate() const
{
  DepthImage image(camera_.width(), camera_.height(), depth_scale_m_, 0, invalid_value_);
  const Transform base_to_optical = camera_.opticalToBase().inverse();
  const Eigen::Vector3f origin_base = camera_.rayOriginBase();
  for (int v = 0; v < camera_.height(); ++v) {
    for (int u = 0; u < camera_.width(); ++u) {
      const Ray ray(
        origin_base,
        camera_.rayDirectionBase(static_cast<float>(u) + 0.5f, static_cast<float>(v) + 0.5f));
      RayHit hit;
      if (!scene_.intersectNearest(ray, &hit)) {
        continue;
      }
      const float axial_depth_m = base_to_optical.transformPoint(hit.point()).z();
      if (axial_depth_m < near_m_ || axial_depth_m > far_m_) {
        continue;
      }
      const double scaled_depth =
        static_cast<double>(axial_depth_m) / static_cast<double>(depth_scale_m_);
      if (
        !std::isfinite(scaled_depth) || scaled_depth < 0.5 ||
        scaled_depth > static_cast<double>(std::numeric_limits<std::uint16_t>::max()) + 0.5) {
        continue;
      }
      const long long quantized = static_cast<long long>(std::llround(scaled_depth));
      if (
        quantized <= 0 || quantized > std::numeric_limits<std::uint16_t>::max() ||
        quantized == static_cast<long long>(invalid_value_)) {
        continue;
      }
      image.set(u, v, static_cast<std::uint16_t>(quantized));
    }
  }
  return image;
}

}  // namespace synthetic
}  // namespace tsdf_esdf
