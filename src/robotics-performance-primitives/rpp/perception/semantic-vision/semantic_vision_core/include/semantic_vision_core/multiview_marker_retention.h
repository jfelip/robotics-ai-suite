// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MULTIVIEW_MARKER_RETENTION_H_
#define SEMANTIC_VISION_CORE__MULTIVIEW_MARKER_RETENTION_H_

#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace semantic_vision
{

struct MultiviewMarkerIdentity
{
  std::string marker_namespace;
  int marker_id = 0;

  bool operator<(const MultiviewMarkerIdentity & other) const;
};

class MultiviewMarkerRetention final
{
public:
  explicit MultiviewMarkerRetention(std::uint32_t misses_before_expiry = 2U);

  std::vector<MultiviewMarkerIdentity> update(
    const std::set<MultiviewMarkerIdentity> & current, const std::string & updated_camera_id,
    bool force_expire_camera);

  std::size_t active_count() const;

private:
  bool belongs_to_camera(
    const MultiviewMarkerIdentity & identity, const std::string & camera_id) const;

  std::uint32_t misses_before_expiry_ = 2U;
  std::map<MultiviewMarkerIdentity, std::uint32_t> active_misses_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MULTIVIEW_MARKER_RETENTION_H_
