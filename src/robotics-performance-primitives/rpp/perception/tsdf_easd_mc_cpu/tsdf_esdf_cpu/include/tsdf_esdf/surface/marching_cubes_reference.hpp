// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_SURFACE_MARCHING_CUBES_REFERENCE_HPP
#define TSDF_ESDF_SURFACE_MARCHING_CUBES_REFERENCE_HPP

#include <cstddef>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/surface/surface.hpp>

namespace tsdf_esdf
{

enum class ZeroCrossingInterpolation
{
  LinearEdge,
  CubicHermiteEdge
};

struct MarchingCubesStats
{
  std::size_t cells_visited = 0u;
  std::size_t cells_incomplete = 0u;
  std::size_t cells_complete = 0u;
  std::size_t cells_with_surface = 0u;
  std::size_t triangles_emitted = 0u;
};

class MarchingCubesReference
{
public:
  explicit MarchingCubesReference(
    ZeroCrossingInterpolation interpolation = ZeroCrossingInterpolation::LinearEdge,
    bool compute_vertex_normals = true)
  : interpolation_(interpolation), compute_vertex_normals_(compute_vertex_normals)
  {
  }

  Surface extract(const TsdfVolume & tsdf) const;
  void extractInto(const TsdfVolume & tsdf, Surface * surface) const;
  void extractInto(const TsdfVolume & tsdf, Surface * surface, MarchingCubesStats * stats) const;

private:
  ZeroCrossingInterpolation interpolation_;
  bool compute_vertex_normals_;
};

}  // namespace tsdf_esdf

#endif
