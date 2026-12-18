// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_ESDF_CONSUMER_HEALTH_HPP
#define TSDF_ESDF_ROS_ESDF_CONSUMER_HEALTH_HPP

#include <cstdint>
#include <string>

namespace tsdf_esdf_ros
{

enum class EsdfConsumerHealthState
{
  NoProduct,
  Rejecting,
  Valid,
  Stale,
};

struct EsdfConsumerHealthSnapshot
{
  std::uint64_t received_products = 0u;
  std::uint64_t accepted_products = 0u;
  std::uint64_t rejected_products = 0u;
  std::int64_t last_received_age_ms = -1;
  std::int64_t last_accepted_age_ms = -1;
  std::int64_t stale_timeout_ms = 2000;
};

inline EsdfConsumerHealthState classifyEsdfConsumerHealth(
  const EsdfConsumerHealthSnapshot & snapshot)
{
  if (snapshot.accepted_products == 0u) {
    return snapshot.received_products == 0u ? EsdfConsumerHealthState::NoProduct
                                            : EsdfConsumerHealthState::Rejecting;
  }
  return snapshot.last_accepted_age_ms >= snapshot.stale_timeout_ms
           ? EsdfConsumerHealthState::Stale
           : EsdfConsumerHealthState::Valid;
}

inline const char * toString(EsdfConsumerHealthState state)
{
  switch (state) {
    case EsdfConsumerHealthState::NoProduct:
      return "NO_PRODUCT";
    case EsdfConsumerHealthState::Rejecting:
      return "REJECTING";
    case EsdfConsumerHealthState::Valid:
      return "VALID";
    case EsdfConsumerHealthState::Stale:
      return "STALE";
  }
  return "UNKNOWN";
}

}  // namespace tsdf_esdf_ros

#endif
