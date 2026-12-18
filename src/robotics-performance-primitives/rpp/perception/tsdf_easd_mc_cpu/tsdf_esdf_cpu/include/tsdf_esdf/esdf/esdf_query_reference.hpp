// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ESDF_ESDF_QUERY_REFERENCE_HPP
#define TSDF_ESDF_ESDF_ESDF_QUERY_REFERENCE_HPP

#include <Eigen/Core>
#include <cstdint>
#include <tsdf_esdf/field/esdf_volume.hpp>

namespace tsdf_esdf
{

// Test-only correctness oracle. Consumer code must use EsdfFieldQuery, which
// retains one immutable EsdfFieldGeneration and has no Eigen public boundary.

enum EsdfSampleStatus : std::uint8_t
{
  EsdfSampleValid = 1u << 0,
  EsdfSampleOutside = 1u << 1,
  EsdfSampleUnseen = 1u << 2,
  EsdfSampleMasked = 1u << 3,
  EsdfSampleInvalidGradient = 1u << 4
};

struct EsdfSample
{
  float distance_m;
  Eigen::Vector3f gradient;
  std::uint8_t status;
  std::uint64_t grid_version;

  bool valid() const { return (status & static_cast<std::uint8_t>(EsdfSampleValid)) != 0u; }
};

class EsdfQueryReference
{
public:
  explicit EsdfQueryReference(const EsdfVolume & volume);

  const Grid & grid() const { return volume_.grid(); }
  std::uint64_t gridVersion() const { return grid_version_; }
  EsdfSample query(const Eigen::Vector3f & point_m) const;

private:
  const EsdfVolume & volume_;
  std::uint64_t grid_version_;
};

}  // namespace tsdf_esdf

#endif
