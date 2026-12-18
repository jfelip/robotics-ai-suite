// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MULTIVIEW_E03_CLIQUE_EXTRACTOR_H_
#define SEMANTIC_VISION_CORE__MULTIVIEW_E03_CLIQUE_EXTRACTOR_H_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "semantic_vision_core/multiview_base_geometry.h"
#include "semantic_vision_core/multiview_semantic_candidate_graph.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

struct MultiviewE03CliqueCandidate
{
  std::vector<std::size_t> member_indices;
  bool ambiguous = false;
  bool singleton_unresolved = false;
  int class_id = -1;
  std::string class_name;
  std::uint32_t identity_hash = 0U;
  std::string display_hash;
  std::string label;
};

Status extract_multiview_e03_clique_candidates(
  const std::vector<BaseFrameSemanticSurflet> & surflets,
  const std::vector<MultiviewSemanticCandidateEdge> & edges,
  std::vector<MultiviewE03CliqueCandidate> & output);

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MULTIVIEW_E03_CLIQUE_EXTRACTOR_H_
