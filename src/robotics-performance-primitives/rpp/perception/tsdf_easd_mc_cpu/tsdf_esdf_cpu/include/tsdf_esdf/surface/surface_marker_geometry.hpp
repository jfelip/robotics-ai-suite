// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_SURFACE_SURFACE_MARKER_GEOMETRY_HPP
#define TSDF_ESDF_SURFACE_SURFACE_MARKER_GEOMETRY_HPP

#include <Eigen/Core>
#include <cstddef>
#include <tsdf_esdf/surface/surface.hpp>
#include <vector>

namespace tsdf_esdf
{

// ROS-free equivalent of a TRIANGLE_LIST marker payload. The ROS adapter maps
// points to geometry_msgs/Point and preserves the product grid frame.
struct SurfaceMarkerGeometry
{
  std::vector<Eigen::Vector3f> points;
  std::vector<Eigen::Vector3f> normals;
  std::vector<float> scalar_values;
};

SurfaceMarkerGeometry makeSurfaceMarkerGeometry(const Surface & surface);

}  // namespace tsdf_esdf

#endif
