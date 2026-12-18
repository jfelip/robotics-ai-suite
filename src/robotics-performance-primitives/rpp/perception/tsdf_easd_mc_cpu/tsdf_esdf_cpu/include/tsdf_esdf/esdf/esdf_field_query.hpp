// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ESDF_ESDF_FIELD_QUERY_HPP
#define TSDF_ESDF_ESDF_ESDF_FIELD_QUERY_HPP

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <tsdf_esdf/esdf/esdf_field_generation.hpp>

namespace tsdf_esdf
{

// Read-only, allocation-free query access to one immutable ESDF generation.
// The shared_ptr keeps the selected generation alive for the lifetime of this
// query object. Construct one query per consumer work cycle so all points in
// that cycle observe one consistent field version.
class EsdfFieldQuery
{
public:
  // Throws std::invalid_argument when generation is null.
  explicit EsdfFieldQuery(const std::shared_ptr<const EsdfFieldGeneration> & generation);

  const EsdfFieldGeneration & generation() const { return *generation_; }
  const EsdfFieldMetadata & metadata() const { return generation_->metadata(); }
  const std::string & frameId() const { return metadata().frame_id; }
  std::uint64_t fieldVersion() const { return metadata().field_version; }

  // Queries a point in the grid frame. A complete eight-voxel center stencil
  // is required; outside and boundary points return an invalid status.
  EsdfQueryResult query(const Vec3f & point_m) const;

  // Writes count results into caller-owned storage. For count == 0, either
  // pointer may be null. For count > 0, both pointers must be non-null or
  // std::invalid_argument is thrown. No query-time allocation occurs.
  void queryBatch(const Vec3f * points_m, std::size_t count, EsdfQueryResult * results) const;

private:
  std::shared_ptr<const EsdfFieldGeneration> generation_;
};

}  // namespace tsdf_esdf

#endif
