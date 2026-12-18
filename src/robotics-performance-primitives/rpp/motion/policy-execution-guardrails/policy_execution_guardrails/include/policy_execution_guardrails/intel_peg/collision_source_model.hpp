// SPDX-FileCopyrightText: 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "policy_execution_guardrails/intel_peg/fcl_collision_rows.hpp"
#include "policy_execution_guardrails/intel_peg/urdf_collision_model.hpp"

#include <string>
#include <vector>

namespace policy_execution_guardrails::intel_peg {

// All URDF links, sorted by name, independent of the selected solver chain or
// geometry count. Each rigid group is its smallest sorted source index.
// Rejects empty/duplicate names, incomplete edge metadata and non-tree models.
std::vector<CollisionSourceLink>
BuildCollisionSourceLinks(const ChainDescription &description);

// Exact names take precedence over a unique "_" + requested suffix. Never
// resolves to an ancestor. Unknown/ambiguous names throw std::invalid_argument
// with the parameter, requested name and candidate names.
int ResolveCollisionSourceLink(const std::vector<CollisionSourceLink> &links,
                               const std::string &requested,
                               const std::string &parameter_name);

struct CollisionRowIdentity {
  std::string robot_link;
  std::string obstacle_name;
  std::string constraint_type;
};

// Classification: 0 = collision, 1 = self_collision, 2 = esdf. Source vectors
// must be empty (legacy) or row-sized; -1 denotes an unknown source. Present
// identity vectors must be row-sized, and a fallback needs its legacy index.
// Runtime obstacle names are indexed by obstacle_indices, including the static
// URDF prefix. Packed robot/vertex indices are never used for link identity.
// ESDF rows have no obstacle source (absent vector or -1), only a robot source.
// Throws std::out_of_range for an invalid row and std::invalid_argument for
// malformed identity metadata. Numerical constraint fields are not inspected.
CollisionRowIdentity DescribeCollisionRow(
    const FclCollisionRows &rows, int row,
    const std::vector<CollisionSourceLink> &links,
    const std::vector<std::string> &obstacle_names);

} // namespace policy_execution_guardrails::intel_peg