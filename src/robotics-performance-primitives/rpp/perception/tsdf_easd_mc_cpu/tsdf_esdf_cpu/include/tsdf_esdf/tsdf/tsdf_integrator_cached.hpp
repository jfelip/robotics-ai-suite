// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_TSDF_TSDF_INTEGRATOR_CACHED_HPP
#define TSDF_ESDF_TSDF_TSDF_INTEGRATOR_CACHED_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>
#include <tsdf_esdf/input/depth_image_view.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_reference.hpp>
#include <vector>

namespace tsdf_esdf
{

class TsdfCameraCache
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  TsdfCameraCache(const Grid & grid, const CameraModel & camera);
  TsdfCameraCache(const Grid & grid, const CameraModel & camera, const DepthImage & depth_contract);
  TsdfCameraCache(
    const Grid & grid, const CameraModel & camera, const ConstDepthImageView & depth_contract);

  const Grid & grid() const { return grid_; }
  std::size_t size() const { return pixel_u_.size(); }
  std::size_t projectedVoxelCount() const { return projected_count_; }
  std::size_t regionVoxelCount() const;
  std::size_t cacheBytes() const;
  bool matches(const Grid & grid, const CameraModel & camera, const DepthImage & depth) const;
  bool matches(
    const Grid & grid, const CameraModel & camera, const ConstDepthImageView & depth) const;
  bool matchesDepth(const DepthImage & depth) const;
  bool matchesDepth(const ConstDepthImageView & depth) const;
  int minX() const { return min_x_; }
  int minY() const { return min_y_; }
  int minZ() const { return min_z_; }
  int maxX() const { return max_x_; }
  int maxY() const { return max_y_; }
  int maxZ() const { return max_z_; }
  int cameraWidth() const { return camera_width_; }
  int cameraHeight() const { return camera_height_; }
  bool projected(std::size_t index) const { return projected_[index] != 0u; }
  std::size_t depthOffset(std::size_t index) const
  {
    return static_cast<std::size_t>(depth_offset_[index]);
  }
  int pixelU(std::size_t index) const { return pixel_u_[index]; }
  int pixelV(std::size_t index) const { return pixel_v_[index]; }
  float voxelDepth(std::size_t index) const { return voxel_depth_[index]; }
  const std::string & opticalFrameId() const { return optical_frame_id_; }
  const std::string & baseFrameId() const { return base_frame_id_; }

private:
  Grid grid_;
  std::vector<std::uint8_t> projected_;
  std::vector<std::uint32_t> depth_offset_;
  std::vector<int> pixel_u_;
  std::vector<int> pixel_v_;
  std::vector<float> voxel_depth_;
  std::size_t projected_count_;
  int min_x_;
  int min_y_;
  int min_z_;
  int max_x_;
  int max_y_;
  int max_z_;
  int camera_width_;
  int camera_height_;
  float fx_;
  float fy_;
  float cx_;
  float cy_;
  bool has_depth_contract_;
  float depth_scale_m_;
  std::uint16_t invalid_value_;
  std::size_t row_stride_pixels_;
  Eigen::Isometry3f optical_to_base_;
  std::string optical_frame_id_;
  std::string base_frame_id_;
};

class TsdfIntegratorCached
{
public:
  TsdfIntegratorCached(float truncation_distance_m, std::uint16_t maximum_weight = 65535u);

  float truncationDistance() const { return truncation_distance_m_; }
  std::uint16_t maximumWeight() const { return maximum_weight_; }

  TsdfIntegrationStats integrate(
    const DepthImage & depth, const TsdfCameraCache & cache, TsdfVolume * volume) const;
  TsdfIntegrationStats integrate(
    const ConstDepthImageView & depth, const TsdfCameraCache & cache, TsdfVolume * volume) const;
  TsdfIntegrationStats integrate(
    const DepthImage & depth, const CameraModel & camera, const TsdfCameraCache & cache,
    TsdfVolume * volume) const;

private:
  float truncation_distance_m_;
  std::uint16_t maximum_weight_;
};

}  // namespace tsdf_esdf

#endif
