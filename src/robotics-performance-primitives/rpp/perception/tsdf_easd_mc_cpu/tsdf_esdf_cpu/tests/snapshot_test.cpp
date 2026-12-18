// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>

int main()
{
  using namespace tsdf_esdf;

  const Grid grid(2, 1, 1, 1.0f, Eigen::Vector3f::Zero());
  TsdfVolume tsdf(grid);
  EsdfVolume esdf(grid);
  tsdf.tsdfData()[0] = -0.25f;
  tsdf.weightData()[0] = 7u;
  tsdf.flagsData()[0] = VoxelFlags::Observed;
  esdf.esdfData()[0] = -0.5f;
  esdf.flagsData()[0] = VoxelFlags::Occupied;

  Surface surface;
  surface.addTriangle(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY());
  const FieldSnapshot snapshot(tsdf, esdf, surface);
  const float snapshot_tsdf = snapshot.tsdf(0u);
  const float snapshot_esdf = snapshot.esdf(0u);
  const std::uint16_t snapshot_weight = snapshot.weight(0u);
  tsdf.tsdfData()[0] = 0.75f;
  tsdf.weightData()[0] = 99u;
  esdf.esdfData()[0] = 0.25f;
  surface.clear();

  assert(std::fabs(snapshot.tsdf(0u) - snapshot_tsdf) <= 1e-6f);
  assert(std::fabs(snapshot.esdf(0u) - snapshot_esdf) <= 1e-6f);
  assert(snapshot.weight(0u) == snapshot_weight);
  assert(snapshot.surfaceVertexCount() == 3u);
  assert(snapshot.surfaceTriangleCount() == 1u);
  assert(snapshot.surfaceVerticesXYZ().size() == 9u);
  assert(snapshot.surfaceNormalsXYZ().size() == 9u);
  assert(snapshot.surfaceScalarValues().size() == 3u);
  assert(snapshot.configurationVersion() != 0u);

  const Grid other_grid(3, 1, 1, 1.0f, Eigen::Vector3f::Zero());
  EsdfVolume other_esdf(other_grid);
  bool threw = false;
  try {
    const FieldSnapshot invalid(tsdf, other_esdf, surface);
    (void)invalid;
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  std::cout << "Wave 7 snapshot tests passed\n";
  return 0;
}
