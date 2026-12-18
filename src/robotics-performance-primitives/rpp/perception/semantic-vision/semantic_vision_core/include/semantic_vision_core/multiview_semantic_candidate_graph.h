// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MULTIVIEW_SEMANTIC_CANDIDATE_GRAPH_H_
#define SEMANTIC_VISION_CORE__MULTIVIEW_SEMANTIC_CANDIDATE_GRAPH_H_

#include <cstddef>
#include <vector>

#include "semantic_vision_core/multiview_base_geometry.h"

namespace semantic_vision
{

enum class MultiviewEdgeLevel
{
  kE00RemoteCandidate,
  kE01ExtentNearCandidate,
  kE02ObbContact,
  kE03ConvexHullContact,
};

struct MultiviewSemanticCandidateEdge
{
  std::size_t first_surflet = 0U;
  std::size_t second_surflet = 0U;
  double centroid_distance_m = 0.0;
  double maximum_obb_extent_m = 0.0;
  bool spatially_far = false;
  MultiviewEdgeLevel level = MultiviewEdgeLevel::kE00RemoteCandidate;
};

std::vector<MultiviewSemanticCandidateEdge> build_multiview_semantic_candidate_edges(
  const std::vector<BaseFrameSemanticSurflet> & surflets);

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MULTIVIEW_SEMANTIC_CANDIDATE_GRAPH_H_
