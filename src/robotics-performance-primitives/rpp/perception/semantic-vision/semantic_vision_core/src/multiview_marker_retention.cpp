// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/multiview_marker_retention.h"

#include <stdexcept>

namespace semantic_vision
{

bool MultiviewMarkerIdentity::operator<(const MultiviewMarkerIdentity & other) const
{
  if (marker_namespace != other.marker_namespace) {
    return marker_namespace < other.marker_namespace;
  }
  return marker_id < other.marker_id;
}

MultiviewMarkerRetention::MultiviewMarkerRetention(std::uint32_t misses_before_expiry)
: misses_before_expiry_(misses_before_expiry)
{
  if (misses_before_expiry_ == 0U) {
    throw std::invalid_argument("marker retention requires at least one miss before expiry");
  }
}

std::vector<MultiviewMarkerIdentity> MultiviewMarkerRetention::update(
  const std::set<MultiviewMarkerIdentity> & current, const std::string & updated_camera_id,
  bool force_expire_camera)
{
  for (const MultiviewMarkerIdentity & identity : current) {
    active_misses_[identity] = 0U;
  }

  std::vector<MultiviewMarkerIdentity> expired;
  for (auto iterator = active_misses_.begin(); iterator != active_misses_.end();) {
    if (
      current.count(iterator->first) != 0U ||
      !belongs_to_camera(iterator->first, updated_camera_id)) {
      ++iterator;
      continue;
    }
    if (force_expire_camera) {
      expired.push_back(iterator->first);
      iterator = active_misses_.erase(iterator);
      continue;
    }
    if (iterator->second < misses_before_expiry_) {
      ++iterator->second;
    }
    if (iterator->second >= misses_before_expiry_) {
      expired.push_back(iterator->first);
      iterator = active_misses_.erase(iterator);
    } else {
      ++iterator;
    }
  }
  return expired;
}

std::size_t MultiviewMarkerRetention::active_count() const { return active_misses_.size(); }

bool MultiviewMarkerRetention::belongs_to_camera(
  const MultiviewMarkerIdentity & identity, const std::string & camera_id) const
{
  if (camera_id.empty()) {
    return false;
  }
  const std::string prefix = camera_id + "/";
  return identity.marker_namespace.compare(0U, prefix.size(), prefix) == 0;
}

}  // namespace semantic_vision
