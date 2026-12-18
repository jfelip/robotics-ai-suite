// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/multiview_semantic_candidate_graph.h"

#include <algorithm>

#include "semantic_vision_core/multiview_obb_contact.h"

namespace semantic_vision
{

std::vector<MultiviewSemanticCandidateEdge> build_multiview_semantic_candidate_edges(
  const std::vector<BaseFrameSemanticSurflet> & surflets)
{
  std::vector<MultiviewSemanticCandidateEdge> edges;
  for (std::size_t first = 0U; first < surflets.size(); ++first) {
    if (!surflets[first].geometry_valid) {
      continue;
    }
    for (std::size_t second = first + 1U; second < surflets.size(); ++second) {
      if (
        !surflets[second].geometry_valid ||
        surflets[first].identity.camera_id == surflets[second].identity.camera_id ||
        surflets[first].class_id != surflets[second].class_id) {
        continue;
      }
      const double centroid_distance_m =
        cv::norm(surflets[first].arithmetic_centroid - surflets[second].arithmetic_centroid);
      const double first_maximum_extent_m = std::max(
        {surflets[first].obb.size[0], surflets[first].obb.size[1], surflets[first].obb.size[2]});
      const double second_maximum_extent_m = std::max(
        {surflets[second].obb.size[0], surflets[second].obb.size[1], surflets[second].obb.size[2]});
      const double maximum_obb_extent_m = std::max(first_maximum_extent_m, second_maximum_extent_m);
      const bool spatially_far = centroid_distance_m > maximum_obb_extent_m;
      const MultiviewEdgeLevel level =
        oriented_boxes_intersect_sat(surflets[first].obb, surflets[second].obb)
          ? MultiviewEdgeLevel::kE02ObbContact
          : (spatially_far ? MultiviewEdgeLevel::kE00RemoteCandidate
                           : MultiviewEdgeLevel::kE01ExtentNearCandidate);
      edges.push_back(MultiviewSemanticCandidateEdge{
        first, second, centroid_distance_m, maximum_obb_extent_m, spatially_far, level});
    }
  }
  return edges;
}

}  // namespace semantic_vision
