// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ESDF_FIELD_GENERATION_HPP
#define TSDF_ESDF_ESDF_FIELD_GENERATION_HPP

#include <cstddef>
#include <cstdint>
#include <tsdf_esdf/esdf/esdf_query_types.hpp>
#include <vector>

namespace tsdf_esdf
{

// Owns one complete ESDF and its voxel flags. The constructor validates the
// metadata and copies both input arrays. After construction, the generation is
// immutable and safe for concurrent readers. Producers may publish instances
// through shared_ptr<const EsdfFieldGeneration>; consumers must not retain the
// constructor input buffers as part of the query contract.
class EsdfFieldGeneration
{
public:
  // Throws std::invalid_argument for malformed metadata, unsupported semantic
  // versions, reserved flags, null buffers, or a mismatched element count.
  EsdfFieldGeneration(
    const EsdfFieldMetadata & metadata, const float * esdf_values, const std::uint8_t * flags,
    std::size_t element_count);

  // Returns the immutable grid, frame, and semantic-version metadata.
  const EsdfFieldMetadata & metadata() const { return metadata_; }
  std::size_t size() const { return esdf_.size(); }
  const float * esdfData() const { return esdf_.data(); }
  const std::uint8_t * flagsData() const { return flags_.data(); }
  float esdf(std::size_t index) const { return esdf_[index]; }
  std::uint8_t flags(std::size_t index) const { return flags_[index]; }

private:
  EsdfFieldMetadata metadata_;
  std::vector<float> esdf_;
  std::vector<std::uint8_t> flags_;
};

}  // namespace tsdf_esdf

#endif
