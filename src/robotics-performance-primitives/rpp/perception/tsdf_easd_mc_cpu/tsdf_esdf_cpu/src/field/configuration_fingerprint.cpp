// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <cstring>
#include <stdexcept>
#include <tsdf_esdf/field/configuration_fingerprint.hpp>

namespace tsdf_esdf
{
namespace
{

class FingerprintBuilder
{
public:
  void addBytes(const void * data, std::size_t size)
  {
    const unsigned char * bytes = static_cast<const unsigned char *>(data);
    for (std::size_t index = 0u; index < size; ++index) {
      hash_ ^= static_cast<std::uint64_t>(bytes[index]);
      hash_ *= 1099511628211ULL;
    }
  }

  template <typename T>
  void add(const T & value)
  {
    addBytes(&value, sizeof(value));
  }

  void addString(const std::string & value)
  {
    const std::uint64_t size = static_cast<std::uint64_t>(value.size());
    add(size);
    addBytes(value.data(), value.size());
  }

  std::uint64_t value() const { return hash_; }

private:
  std::uint64_t hash_ = 1469598103934665603ULL;
};

void addFloat(FingerprintBuilder * builder, float value)
{
  std::uint32_t bits = 0u;
  std::memcpy(&bits, &value, sizeof(bits));
  builder->add(bits);
}

void addCamera(FingerprintBuilder * builder, const CameraModel & camera)
{
  builder->add(camera.width());
  builder->add(camera.height());
  addFloat(builder, camera.fx());
  addFloat(builder, camera.fy());
  addFloat(builder, camera.cx());
  addFloat(builder, camera.cy());
  builder->addString(camera.opticalFrameId());
  builder->addString(camera.baseFrameId());
  const Eigen::Matrix4f matrix = camera.opticalToBase().isometry().matrix();
  for (int row = 0; row < 4; ++row) {
    for (int column = 0; column < 4; ++column) {
      addFloat(builder, matrix(row, column));
    }
  }
}

void addDepthFormat(FingerprintBuilder * builder, const DepthImage & depth)
{
  builder->add(depth.width());
  builder->add(depth.height());
  const std::uint64_t stride = static_cast<std::uint64_t>(depth.rowStridePixels());
  builder->add(stride);
  addFloat(builder, depth.depthScale());
  builder->add(depth.invalidValue());
  builder->addString(depth.frameId());
}

}  // namespace

std::uint64_t configurationFingerprint(const ConfigurationFingerprintInput & configuration)
{
  if (
    !std::isfinite(configuration.tsdf_truncation_distance_m) ||
    configuration.tsdf_truncation_distance_m <= 0.0f ||
    !std::isfinite(configuration.esdf_surface_threshold) ||
    configuration.esdf_surface_threshold < 0.0f ||
    !std::isfinite(configuration.robot_mask_padding_m) ||
    configuration.robot_mask_padding_m < 0.0f) {
    throw std::invalid_argument("configuration fingerprint contains invalid distances");
  }
  if (configuration.cameras.size() != configuration.depth_formats.size()) {
    throw std::invalid_argument("configuration camera/depth format count mismatch");
  }

  FingerprintBuilder builder;
  builder.add(configuration.grid.nx());
  builder.add(configuration.grid.ny());
  builder.add(configuration.grid.nz());
  addFloat(&builder, configuration.grid.voxelSize());
  for (int component = 0; component < 3; ++component) {
    addFloat(&builder, configuration.grid.origin()[component]);
  }
  builder.addString(configuration.grid.frameId());
  addFloat(&builder, configuration.tsdf_truncation_distance_m);
  addFloat(&builder, configuration.esdf_surface_threshold);
  const std::uint8_t seed_policy = static_cast<std::uint8_t>(configuration.esdf_seed_policy);
  builder.add(seed_policy);
  const std::uint64_t camera_count = static_cast<std::uint64_t>(configuration.cameras.size());
  builder.add(camera_count);
  for (std::size_t index = 0u; index < configuration.cameras.size(); ++index) {
    addCamera(&builder, configuration.cameras[index]);
    addDepthFormat(&builder, configuration.depth_formats[index]);
  }
  builder.add(configuration.camera_calibration_version);
  builder.add(configuration.robot_model_version);
  addFloat(&builder, configuration.robot_mask_padding_m);
  builder.add(configuration.robot_mask_configuration_version);
  return builder.value();
}

std::uint64_t gridConfigurationFingerprint(const Grid & grid)
{
  FingerprintBuilder builder;
  builder.addString(grid.frameId());
  const std::uint8_t separator = 0u;
  builder.add(separator);
  builder.add(grid.nx());
  builder.add(grid.ny());
  builder.add(grid.nz());
  addFloat(&builder, grid.voxelSize());
  for (int component = 0; component < 3; ++component) {
    addFloat(&builder, grid.origin()[component]);
  }
  return builder.value();
}

}  // namespace tsdf_esdf
