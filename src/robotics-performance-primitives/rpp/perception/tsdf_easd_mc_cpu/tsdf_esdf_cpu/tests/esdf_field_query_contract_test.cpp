// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <tsdf_esdf/esdf/esdf_field_generation.hpp>
#include <tsdf_esdf/esdf/esdf_field_query.hpp>
#include <tsdf_esdf/esdf/esdf_query_reference.hpp>
#include <tsdf_esdf/field/esdf_volume.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <vector>

namespace
{

void requireNear(float actual, float expected, float tolerance)
{
  assert(std::fabs(actual - expected) <= tolerance);
}

tsdf_esdf::EsdfFieldMetadata metadata()
{
  tsdf_esdf::EsdfFieldMetadata value = {4,           4,   4,  1.0f, {0.0f, 0.0f, 0.0f},
                                        "base_link", 17u, 1u, 1u,   1u};
  return value;
}

}  // namespace

int main()
{
  using namespace tsdf_esdf;

  const EsdfFieldMetadata field_metadata = metadata();
  std::vector<float> values(64u, 0.0f);
  std::vector<std::uint8_t> flags(64u, VoxelFlags::Observed);
  for (int z = 0; z < field_metadata.nz; ++z) {
    for (int y = 0; y < field_metadata.ny; ++y) {
      for (int x = 0; x < field_metadata.nx; ++x) {
        const std::size_t index =
          static_cast<std::size_t>(x) +
          4u * (static_cast<std::size_t>(y) + 4u * static_cast<std::size_t>(z));
        values[index] =
          static_cast<float>(x) + 2.0f * static_cast<float>(y) + 3.0f * static_cast<float>(z);
      }
    }
  }

  const std::shared_ptr<const EsdfFieldGeneration> generation(
    new EsdfFieldGeneration(field_metadata, values.data(), flags.data(), values.size()));
  const EsdfFieldQuery query(generation);
  const EsdfQueryResult sample = query.query({1.5f, 1.5f, 1.5f});
  assert(sample.valid());
  requireNear(sample.distance_m, 6.0f, 1.0e-6f);
  requireNear(sample.gradient_m_inv.x, 1.0f, 1.0e-6f);
  requireNear(sample.gradient_m_inv.y, 2.0f, 1.0e-6f);
  requireNear(sample.gradient_m_inv.z, 3.0f, 1.0e-6f);
  assert(sample.base_x == 1 && sample.base_y == 1 && sample.base_z == 1);
  assert(sample.field_version == 17u);
  assert(query.frameId() == "base_link");

  const Grid reference_grid(4, 4, 4, 1.0f, Eigen::Vector3f::Zero(), "base_link");
  EsdfVolume reference_volume(reference_grid);
  for (std::size_t index = 0u; index < values.size(); ++index) {
    reference_volume.esdfData()[index] = values[index];
    reference_volume.flagsData()[index] = flags[index];
  }
  const EsdfSample reference = EsdfQueryReference(reference_volume).query({1.5f, 1.5f, 1.5f});
  assert(reference.valid());
  requireNear(sample.distance_m, reference.distance_m, 1.0e-6f);
  requireNear(sample.gradient_m_inv.x, reference.gradient.x(), 1.0e-6f);
  requireNear(sample.gradient_m_inv.y, reference.gradient.y(), 1.0e-6f);
  requireNear(sample.gradient_m_inv.z, reference.gradient.z(), 1.0e-6f);

  const EsdfQueryResult outside = query.query({-0.1f, 1.5f, 1.5f});
  assert(!outside.valid() && outside.outside());

  const EsdfQueryResult invalid_input =
    query.query({std::numeric_limits<float>::quiet_NaN(), 1.5f, 1.5f});
  assert(!invalid_input.valid() && invalid_input.invalidInput());

  const EsdfQueryResult boundary = query.query({0.0f, 1.5f, 1.5f});
  assert(!boundary.valid() && boundary.boundary());

  flags[21u] = static_cast<std::uint8_t>(VoxelFlags::Unseen);
  const std::shared_ptr<const EsdfFieldGeneration> unknown_generation(
    new EsdfFieldGeneration(field_metadata, values.data(), flags.data(), values.size()));
  const EsdfFieldQuery unknown_query(unknown_generation);
  const EsdfQueryResult unknown = unknown_query.query({1.5f, 1.5f, 1.5f});
  assert(!unknown.valid() && unknown.unknown());
  assert((unknown.stencil_flags & static_cast<std::uint8_t>(VoxelFlags::Unseen)) != 0u);

  flags[21u] = 0u;
  const std::shared_ptr<const EsdfFieldGeneration> unavailable_generation(
    new EsdfFieldGeneration(field_metadata, values.data(), flags.data(), values.size()));
  const EsdfQueryResult unavailable =
    EsdfFieldQuery(unavailable_generation).query({1.5f, 1.5f, 1.5f});
  assert(!unavailable.valid() && unavailable.unknown());

  flags[21u] =
    static_cast<std::uint8_t>(VoxelFlags::Observed | VoxelFlags::Free | VoxelFlags::RobotMask);
  const std::shared_ptr<const EsdfFieldGeneration> masked_generation(
    new EsdfFieldGeneration(field_metadata, values.data(), flags.data(), values.size()));
  const EsdfQueryResult masked = EsdfFieldQuery(masked_generation).query({1.5f, 1.5f, 1.5f});
  assert(masked.valid() && masked.masked());
  requireNear(masked.distance_m, 6.0f, 1.0e-6f);
  requireNear(masked.gradient_m_inv.x, 1.0f, 1.0e-6f);
  requireNear(masked.gradient_m_inv.y, 2.0f, 1.0e-6f);
  requireNear(masked.gradient_m_inv.z, 3.0f, 1.0e-6f);

  flags[21u] = VoxelFlags::Observed;
  values[21u] = std::numeric_limits<float>::quiet_NaN();
  const std::shared_ptr<const EsdfFieldGeneration> invalid_generation(
    new EsdfFieldGeneration(field_metadata, values.data(), flags.data(), values.size()));
  const EsdfQueryResult invalid = EsdfFieldQuery(invalid_generation).query({1.5f, 1.5f, 1.5f});
  assert(!invalid.valid() && invalid.invalid());

  std::vector<Vec3f> points = {{1.5f, 1.5f, 1.5f}, {-1.0f, 1.5f, 1.5f}};
  std::vector<EsdfQueryResult> results(points.size());
  query.queryBatch(points.data(), points.size(), results.data());
  assert(results[0].valid());
  assert(results[1].outside());

  return 0;
}
