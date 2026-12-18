// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ESDF_ESDF_SEED_POLICY_HPP
#define TSDF_ESDF_ESDF_ESDF_SEED_POLICY_HPP

namespace tsdf_esdf
{

enum class EsdfSeedPolicy
{
  ThresholdOnly,
  ThresholdOrSignChange
};

}  // namespace tsdf_esdf

#endif
