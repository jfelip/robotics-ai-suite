// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <memory>
#include <thread>
#include <tsdf_esdf/esdf/esdf_field_generation.hpp>
#include <tsdf_esdf/esdf/esdf_field_query.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <vector>

namespace
{

tsdf_esdf::EsdfFieldMetadata makeMetadata(std::uint64_t version)
{
  tsdf_esdf::EsdfFieldMetadata metadata = {4,           4,       4,  1.0f, {0.0f, 0.0f, 0.0f},
                                           "base_link", version, 1u, 1u,   1u};
  return metadata;
}

std::shared_ptr<const tsdf_esdf::EsdfFieldGeneration> makeGeneration(
  std::uint64_t version, float value)
{
  std::vector<float> values(64u, value);
  std::vector<std::uint8_t> flags(64u, tsdf_esdf::VoxelFlags::Observed);
  return std::shared_ptr<const tsdf_esdf::EsdfFieldGeneration>(new tsdf_esdf::EsdfFieldGeneration(
    makeMetadata(version), values.data(), flags.data(), values.size()));
}

}  // namespace

int main()
{
  using namespace tsdf_esdf;

  std::shared_ptr<const EsdfFieldGeneration> active = makeGeneration(1u, 1.0f);
  std::atomic<bool> producer_done(false);
  std::atomic<bool> failed(false);

  std::thread producer([&active, &producer_done]() {
    for (std::uint64_t version = 2u; version <= 101u; ++version) {
      const std::shared_ptr<const EsdfFieldGeneration> next =
        makeGeneration(version, static_cast<float>(version));
      std::atomic_store(&active, next);
    }
    producer_done.store(true);
  });

  std::thread consumer([&active, &failed]() {
    for (int iteration = 0; iteration < 10000; ++iteration) {
      const std::shared_ptr<const EsdfFieldGeneration> generation = std::atomic_load(&active);
      const EsdfFieldQuery query(generation);
      const std::uint64_t version = query.fieldVersion();
      const EsdfQueryResult result = query.query({1.5f, 1.5f, 1.5f});
      if (
        !result.valid() || result.field_version != version ||
        std::fabs(result.distance_m - static_cast<float>(version)) > 1.0e-6f) {
        failed.store(true);
        return;
      }
    }
  });

  producer.join();
  consumer.join();
  assert(!failed.load());
  assert(producer_done.load());

  const std::shared_ptr<const EsdfFieldGeneration> final_generation = std::atomic_load(&active);
  assert(final_generation->metadata().field_version == 101u);
  return 0;
}
