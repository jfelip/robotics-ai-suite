// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_cached.hpp>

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

}  // namespace

TsdfCameraCache::TsdfCameraCache(const Grid & grid, const CameraModel & camera)
: grid_(grid),
  projected_(grid.voxelCount(), 0u),
  depth_offset_(grid.voxelCount(), 0u),
  pixel_u_(grid.voxelCount(), 0),
  pixel_v_(grid.voxelCount(), 0),
  voxel_depth_(grid.voxelCount(), 0.0f),
  projected_count_(0u),
  min_x_(grid.nx()),
  min_y_(grid.ny()),
  min_z_(grid.nz()),
  max_x_(-1),
  max_y_(-1),
  max_z_(-1),
  camera_width_(camera.width()),
  camera_height_(camera.height()),
  fx_(camera.fx()),
  fy_(camera.fy()),
  cx_(camera.cx()),
  cy_(camera.cy()),
  has_depth_contract_(false),
  depth_scale_m_(0.0f),
  invalid_value_(0u),
  row_stride_pixels_(0u),
  optical_to_base_(camera.opticalToBase().isometry()),
  optical_frame_id_(camera.opticalFrameId()),
  base_frame_id_(camera.baseFrameId())
{
  camera.validateForGrid(grid.frameId());
  for (int z = 0; z < grid.nz(); ++z) {
    for (int y = 0; y < grid.ny(); ++y) {
      for (int x = 0; x < grid.nx(); ++x) {
        const std::size_t index = grid.index(x, y, z);
        Eigen::Vector2f pixel;
        float depth = 0.0f;
        if (!camera.projectBasePoint(grid.voxelCenter(x, y, z), &pixel, &depth)) {
          continue;
        }
        projected_[index] = 1u;
        pixel_u_[index] = static_cast<int>(std::floor(pixel.x()));
        pixel_v_[index] = static_cast<int>(std::floor(pixel.y()));
        depth_offset_[index] = static_cast<std::uint32_t>(
          static_cast<std::size_t>(pixel_v_[index]) * static_cast<std::size_t>(camera.width()) +
          static_cast<std::size_t>(pixel_u_[index]));
        voxel_depth_[index] = depth;
        ++projected_count_;
        min_x_ = std::min(min_x_, x);
        min_y_ = std::min(min_y_, y);
        min_z_ = std::min(min_z_, z);
        max_x_ = std::max(max_x_, x);
        max_y_ = std::max(max_y_, y);
        max_z_ = std::max(max_z_, z);
      }
    }
  }
}

TsdfCameraCache::TsdfCameraCache(
  const Grid & grid, const CameraModel & camera, const DepthImage & depth_contract)
: TsdfCameraCache(grid, camera)
{
  if (depth_contract.width() != camera.width() || depth_contract.height() != camera.height()) {
    throw std::invalid_argument("Depth contract dimensions do not match camera");
  }
  if (depth_contract.frameId().empty() || depth_contract.frameId() != camera.opticalFrameId()) {
    throw std::invalid_argument("Depth contract frame must match camera optical frame");
  }
  has_depth_contract_ = true;
  depth_scale_m_ = depth_contract.depthScale();
  invalid_value_ = depth_contract.invalidValue();
  row_stride_pixels_ = depth_contract.rowStridePixels();
  for (std::size_t index = 0u; index < depth_offset_.size(); ++index) {
    depth_offset_[index] = static_cast<std::uint32_t>(
      static_cast<std::size_t>(pixel_v_[index]) * row_stride_pixels_ +
      static_cast<std::size_t>(pixel_u_[index]));
  }
}

TsdfCameraCache::TsdfCameraCache(
  const Grid & grid, const CameraModel & camera, const ConstDepthImageView & depth_contract)
: TsdfCameraCache(grid, camera)
{
  if (depth_contract.width() != camera.width() || depth_contract.height() != camera.height()) {
    throw std::invalid_argument("Depth contract dimensions do not match camera");
  }
  has_depth_contract_ = true;
  depth_scale_m_ = depth_contract.depthScale();
  invalid_value_ = depth_contract.invalidValue();
  row_stride_pixels_ = depth_contract.rowStridePixels();
  for (std::size_t index = 0u; index < depth_offset_.size(); ++index) {
    depth_offset_[index] = static_cast<std::uint32_t>(
      static_cast<std::size_t>(pixel_v_[index]) * row_stride_pixels_ +
      static_cast<std::size_t>(pixel_u_[index]));
  }
}

std::size_t TsdfCameraCache::regionVoxelCount() const
{
  if (max_x_ < min_x_ || max_y_ < min_y_ || max_z_ < min_z_) {
    return 0u;
  }
  return static_cast<std::size_t>(max_x_ - min_x_ + 1) *
         static_cast<std::size_t>(max_y_ - min_y_ + 1) *
         static_cast<std::size_t>(max_z_ - min_z_ + 1);
}

std::size_t TsdfCameraCache::cacheBytes() const
{
  return projected_.size() * sizeof(projected_[0]) +
         depth_offset_.size() * sizeof(depth_offset_[0]) + pixel_u_.size() * sizeof(pixel_u_[0]) +
         pixel_v_.size() * sizeof(pixel_v_[0]) + voxel_depth_.size() * sizeof(voxel_depth_[0]);
}

bool TsdfCameraCache::matches(
  const Grid & grid, const CameraModel & camera, const DepthImage & depth) const
{
  const Eigen::Isometry3f delta = optical_to_base_.inverse() * camera.opticalToBase().isometry();
  return sameGrid(grid_, grid) && camera_width_ == camera.width() &&
         camera_height_ == camera.height() && std::fabs(fx_ - camera.fx()) <= 1e-7f &&
         std::fabs(fy_ - camera.fy()) <= 1e-7f && std::fabs(cx_ - camera.cx()) <= 1e-7f &&
         std::fabs(cy_ - camera.cy()) <= 1e-7f &&
         (delta.matrix() - Eigen::Matrix4f::Identity()).cwiseAbs().maxCoeff() <= 1e-6f &&
         camera.opticalFrameId() == optical_frame_id_ && camera.baseFrameId() == base_frame_id_ &&
         depth.width() == camera.width() && depth.height() == camera.height() &&
         depth.frameId() == camera.opticalFrameId() && matchesDepth(depth);
}

bool TsdfCameraCache::matches(
  const Grid & grid, const CameraModel & camera, const ConstDepthImageView & depth) const
{
  const Eigen::Isometry3f delta = optical_to_base_.inverse() * camera.opticalToBase().isometry();
  return sameGrid(grid_, grid) && camera_width_ == camera.width() &&
         camera_height_ == camera.height() && std::fabs(fx_ - camera.fx()) <= 1e-7f &&
         std::fabs(fy_ - camera.fy()) <= 1e-7f && std::fabs(cx_ - camera.cx()) <= 1e-7f &&
         std::fabs(cy_ - camera.cy()) <= 1e-7f &&
         (delta.matrix() - Eigen::Matrix4f::Identity()).cwiseAbs().maxCoeff() <= 1e-6f &&
         camera.opticalFrameId() == optical_frame_id_ && camera.baseFrameId() == base_frame_id_ &&
         depth.width() == camera.width() && depth.height() == camera.height() &&
         matchesDepth(depth);
}

bool TsdfCameraCache::matchesDepth(const DepthImage & depth) const
{
  if (depth.width() != camera_width_ || depth.height() != camera_height_) {
    return false;
  }
  if (!has_depth_contract_) {
    return true;
  }
  return std::fabs(depth.depthScale() - depth_scale_m_) <= 1e-12f &&
         depth.invalidValue() == invalid_value_ && depth.rowStridePixels() == row_stride_pixels_;
}

bool TsdfCameraCache::matchesDepth(const ConstDepthImageView & depth) const
{
  if (depth.width() != camera_width_ || depth.height() != camera_height_) {
    return false;
  }
  if (!has_depth_contract_) {
    return true;
  }
  return std::fabs(depth.depthScale() - depth_scale_m_) <= 1e-12f &&
         depth.invalidValue() == invalid_value_ && depth.rowStridePixels() == row_stride_pixels_;
}

TsdfIntegratorCached::TsdfIntegratorCached(
  float truncation_distance_m, std::uint16_t maximum_weight)
: truncation_distance_m_(truncation_distance_m), maximum_weight_(maximum_weight)
{
  if (
    !std::isfinite(truncation_distance_m) || !(truncation_distance_m > 0.0f) ||
    maximum_weight == 0u) {
    throw std::invalid_argument("Invalid TSDF truncation distance or maximum weight");
  }
}

TsdfIntegrationStats TsdfIntegratorCached::integrate(
  const DepthImage & depth, const TsdfCameraCache & cache, TsdfVolume * volume) const
{
  if (volume == NULL) {
    throw std::invalid_argument("TSDF volume must not be null");
  }
  if (depth.width() <= 0 || depth.height() <= 0) {
    throw std::invalid_argument("Depth image dimensions must be positive");
  }
  if (!sameGrid(cache.grid(), volume->grid())) {
    throw std::invalid_argument("Cached grid and TSDF grid must match");
  }
  if (depth.width() != cache.cameraWidth() || depth.height() != cache.cameraHeight()) {
    throw std::invalid_argument("Depth image dimensions do not match cache");
  }
  if (!cache.matchesDepth(depth)) {
    throw std::invalid_argument("Depth format does not match cache contract");
  }
  if (depth.frameId().empty() || depth.frameId() != cache.opticalFrameId()) {
    throw std::invalid_argument("Depth image frame must match cached optical frame");
  }
  TsdfIntegrationStats stats;
  if (cache.maxX() < cache.minX() || cache.maxY() < cache.minY() || cache.maxZ() < cache.minZ()) {
    return stats;
  }
  for (int z = cache.minZ(); z <= cache.maxZ(); ++z) {
    for (int y = cache.minY(); y <= cache.maxY(); ++y) {
      for (int x = cache.minX(); x <= cache.maxX(); ++x) {
        const std::size_t index = cache.grid().index(x, y, z);
        if (!cache.projected(index)) {
          continue;
        }
        if (VoxelFlags::has(volume->flags(index), VoxelFlags::RobotMask)) {
          continue;
        }
        ++stats.projected_voxels;
        const std::uint16_t raw_depth = depth.data()[cache.depthOffset(index)];
        if (raw_depth == depth.invalidValue()) {
          continue;
        }
        ++stats.valid_depth_samples;
        const float signed_distance_m =
          static_cast<float>(raw_depth) * depth.depthScale() - cache.voxelDepth(index);
        // Do not turn camera-occluded voxels behind the first measured surface
        // into occupied space.  They remain unknown until another camera
        // directly observes them.
        if (signed_distance_m < -truncation_distance_m_) {
          continue;
        }
        const float sample =
          std::max(-1.0f, std::min(1.0f, signed_distance_m / truncation_distance_m_));
        const std::uint16_t old_weight = volume->weight(index);
        const std::uint16_t new_weight = old_weight < maximum_weight_
                                           ? static_cast<std::uint16_t>(old_weight + 1u)
                                           : maximum_weight_;
        const float denominator = static_cast<float>(new_weight);
        const float old_contribution =
          old_weight == 0u ? 0.0f : static_cast<float>(new_weight - 1u) * volume->tsdf(index);
        volume->tsdfData()[index] = (old_contribution + sample) / denominator;
        volume->weightData()[index] = new_weight;
        volume->flagsData()[index] = VoxelFlags::Observed;
        ++stats.updated_voxels;
      }
    }
  }
  return stats;
}

TsdfIntegrationStats TsdfIntegratorCached::integrate(
  const ConstDepthImageView & depth, const TsdfCameraCache & cache, TsdfVolume * volume) const
{
  if (volume == NULL) {
    throw std::invalid_argument("TSDF volume must not be null");
  }
  if (
    depth.width() <= 0 || depth.height() <= 0 || !sameGrid(cache.grid(), volume->grid()) ||
    depth.width() != cache.cameraWidth() || depth.height() != cache.cameraHeight() ||
    !cache.matchesDepth(depth)) {
    throw std::invalid_argument("Depth view does not match cached TSDF input");
  }
  TsdfIntegrationStats stats;
  if (cache.maxX() < cache.minX() || cache.maxY() < cache.minY() || cache.maxZ() < cache.minZ()) {
    return stats;
  }
  for (int z = cache.minZ(); z <= cache.maxZ(); ++z) {
    for (int y = cache.minY(); y <= cache.maxY(); ++y) {
      for (int x = cache.minX(); x <= cache.maxX(); ++x) {
        const std::size_t index = cache.grid().index(x, y, z);
        if (
          !cache.projected(index) || VoxelFlags::has(volume->flags(index), VoxelFlags::RobotMask)) {
          continue;
        }
        ++stats.projected_voxels;
        const std::uint16_t raw_depth = depth.atOffset(cache.depthOffset(index));
        if (raw_depth == depth.invalidValue()) {
          continue;
        }
        ++stats.valid_depth_samples;
        const float signed_distance_m =
          static_cast<float>(raw_depth) * depth.depthScale() - cache.voxelDepth(index);
        if (signed_distance_m < -truncation_distance_m_) {
          continue;
        }
        const float sample =
          std::max(-1.0f, std::min(1.0f, signed_distance_m / truncation_distance_m_));
        const std::uint16_t old_weight = volume->weight(index);
        const std::uint16_t new_weight = old_weight < maximum_weight_
                                           ? static_cast<std::uint16_t>(old_weight + 1u)
                                           : maximum_weight_;
        const float old_contribution =
          old_weight == 0u ? 0.0f : static_cast<float>(new_weight - 1u) * volume->tsdf(index);
        volume->tsdfData()[index] = (old_contribution + sample) / static_cast<float>(new_weight);
        volume->weightData()[index] = new_weight;
        volume->flagsData()[index] = VoxelFlags::Observed;
        ++stats.updated_voxels;
      }
    }
  }
  return stats;
}

TsdfIntegrationStats TsdfIntegratorCached::integrate(
  const DepthImage & depth, const CameraModel & camera, const TsdfCameraCache & cache,
  TsdfVolume * volume) const
{
  if (volume == NULL || !cache.matches(volume->grid(), camera, depth)) {
    throw std::invalid_argument("Cached projection metadata does not match input");
  }
  camera.validateForGrid(volume->grid().frameId());
  if (depth.frameId().empty() || depth.frameId() != camera.opticalFrameId()) {
    throw std::invalid_argument("Depth image frame must match camera optical frame");
  }
  return integrate(depth, cache, volume);
}

}  // namespace tsdf_esdf
