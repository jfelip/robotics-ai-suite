// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <stdexcept>
#include <tsdf_esdf/surface/surface_marker_geometry.hpp>

namespace tsdf_esdf
{

SurfaceMarkerGeometry makeSurfaceMarkerGeometry(const Surface & surface)
{
  if (
    surface.vertexCount() != surface.normals().size() ||
    surface.vertexCount() != surface.scalarValues().size() || surface.vertexCount() % 3u != 0u) {
    throw std::invalid_argument("surface marker geometry arrays are inconsistent");
  }
  SurfaceMarkerGeometry geometry;
  geometry.points = surface.vertices();
  geometry.normals = surface.normals();
  geometry.scalar_values = surface.scalarValues();
  return geometry;
}

}  // namespace tsdf_esdf
