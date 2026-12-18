// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cassert>
#include <cstdint>
#include <iostream>
#include <memory>
#include <tsdf_esdf/esdf/esdf_field_generation.hpp>
#include <tsdf_esdf/esdf/esdf_field_query.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <vector>

int main()
{
  using namespace tsdf_esdf;

  const EsdfFieldMetadata metadata = {4,           4,   4,  0.1f, {0.0f, 0.0f, 0.0f},
                                      "base_link", 42u, 1u, 1u,   1u};
  const std::size_t count = static_cast<std::size_t>(metadata.nx) *
                            static_cast<std::size_t>(metadata.ny) *
                            static_cast<std::size_t>(metadata.nz);
  std::vector<float> values(count, 0.0f);
  std::vector<std::uint8_t> flags(count, VoxelFlags::Observed);

  for (int z = 0; z < metadata.nz; ++z) {
    for (int y = 0; y < metadata.ny; ++y) {
      for (int x = 0; x < metadata.nx; ++x) {
        const std::size_t index =
          static_cast<std::size_t>(x) +
          static_cast<std::size_t>(metadata.nx) *
            (static_cast<std::size_t>(y) +
             static_cast<std::size_t>(metadata.ny) * static_cast<std::size_t>(z));
        values[index] = 0.5f + 0.1f * static_cast<float>(x) + 0.2f * static_cast<float>(y) +
                        0.3f * static_cast<float>(z);
      }
    }
  }

  const std::shared_ptr<const EsdfFieldGeneration> generation(
    new EsdfFieldGeneration(metadata, values.data(), flags.data(), count));
  const EsdfFieldQuery query(generation);

  // A consumer acquires one immutable generation and uses it for its work
  // cycle.
  const EsdfQueryResult result = query.query({0.15f, 0.15f, 0.15f});
  assert(result.valid());
  std::cout << "frame=" << query.frameId() << " version=" << query.fieldVersion()
            << " distance_m=" << result.distance_m << " gradient_m_inv=(" << result.gradient_m_inv.x
            << ", " << result.gradient_m_inv.y << ", " << result.gradient_m_inv.z << ")\n";

  return 0;
}
