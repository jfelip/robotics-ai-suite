// SPDX-FileCopyrightText: 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "policy_execution_guardrails/intel_peg/collision_source_model.hpp"

#include <algorithm>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace policy_execution_guardrails::intel_peg {
namespace {

std::string CandidateNames(std::vector<std::string> names) {
  std::sort(names.begin(), names.end());
  std::ostringstream result;
  result << '[';
  for (std::size_t index = 0; index < names.size(); ++index) {
    if (index != 0) {
      result << ", ";
    }
    result << '\'' << names[index] << '\'';
  }
  result << ']';
  return result.str();
}

void ValidateIdentityShape(const Eigen::VectorXi &indices,
                          const Eigen::Index count, const char *name,
                          const bool required = false) {
  if (indices.size() != count && (required || indices.size() != 0)) {
    throw std::invalid_argument(std::string(name) +
                                " must have one entry per collision row" +
                                (required ? "" : " or be empty"));
  }
}

int RowSource(const Eigen::VectorXi &indices, const int row,
              const std::vector<CollisionSourceLink> &links,
              const char *name) {
  if (indices.size() == 0) {
    return -1;
  }
  const int source = indices[row];
  if (source < -1 ||
      (source >= 0 && static_cast<std::size_t>(source) >= links.size())) {
    throw std::invalid_argument(std::string(name) + " has invalid source " +
                                std::to_string(source) + " at row " +
                                std::to_string(row));
  }
  if (source >= 0 && links[source].name.empty()) {
    throw std::invalid_argument(std::string(name) +
                                " refers to an empty source name at row " +
                                std::to_string(row));
  }
  return source;
}

int LegacyIndex(const Eigen::VectorXi &indices, const int row,
                const char *name) {
  if (indices.size() == 0 || indices[row] < 0) {
    throw std::invalid_argument(std::string(name) +
                                " needs a nonnegative legacy index at row " +
                                std::to_string(row));
  }
  return indices[row];
}

// One parentless link per sorted name, initially its own rigid group.
std::vector<CollisionSourceLink>
SortedSourceLinks(std::vector<std::string> names,
                  std::unordered_map<std::string, int> *index_by_name) {
  std::sort(names.begin(), names.end());
  std::vector<CollisionSourceLink> links;
  links.reserve(names.size());
  for (const auto &name : names) {
    if (name.empty() ||
        !index_by_name->emplace(name, static_cast<int>(links.size())).second) {
      throw std::invalid_argument("empty or duplicate collision source name: '" +
                                  name + "'");
    }
    links.push_back({name, -1, static_cast<int>(links.size())});
  }
  return links;
}

void AssignSourceParents(
    const ChainDescription &description,
    const std::unordered_map<std::string, int> &index_by_name,
    std::vector<CollisionSourceLink> *links) {
  for (const auto &[child, parent] : description.parent_link_by_name) {
    const auto child_index = index_by_name.find(child);
    const auto parent_index = index_by_name.find(parent);
    if (child_index == index_by_name.end() ||
        parent_index == index_by_name.end()) {
      throw std::invalid_argument("collision source edge '" + child + "' -> '" +
                                  parent + "' references a missing link");
    }
    if (child == parent) {
      throw std::invalid_argument("collision source parent cycle at '" + child +
                                  "'");
    }
    if (description.fixed_to_parent_by_name.count(child) == 0) {
      throw std::invalid_argument("missing fixed-parent metadata for '" + child +
                                  "'");
    }
    (*links)[child_index->second].parent_index = parent_index->second;
  }
}

void ValidateFixedParentMetadata(const ChainDescription &description) {
  for (const auto &[child, fixed] : description.fixed_to_parent_by_name) {
    (void)fixed;
    if (description.parent_link_by_name.count(child) == 0) {
      throw std::invalid_argument("fixed-parent metadata without a parent for '" +
                                  child + "'");
    }
  }
}

// Walk parents iteratively so malformed/deep models cannot overflow a
// recursive traversal. Every node in a valid URDF reaches its single root.
void ValidateSingleRootedTree(const std::vector<CollisionSourceLink> &links) {
  std::vector<int> state(links.size(), 0);
  std::vector<int> path;
  int root_count = 0;
  for (int index = 0; index < static_cast<int>(links.size()); ++index) {
    root_count += links[index].parent_index == -1 ? 1 : 0;
    path.clear();
    int current = index;
    while (current != -1 && state[current] == 0) {
      state[current] = 1;
      path.push_back(current);
      current = links[current].parent_index;
    }
    if (current != -1 && state[current] == 1) {
      throw std::invalid_argument("collision source parent cycle at '" +
                                  links[current].name + "'");
    }
    for (const int visited : path) {
      state[visited] = 2;
    }
  }
  if (root_count != 1) {
    throw std::invalid_argument("collision source model must have exactly one "
                                "root; found " + std::to_string(root_count));
  }
}

int GroupRepresentative(std::vector<int> *groups, int index) {
  while ((*groups)[index] != index) {
    (*groups)[index] = (*groups)[(*groups)[index]];
    index = (*groups)[index];
  }
  return index;
}

// Union only fixed edges, never geometries sharing a solver-chain anchor.
void AssignRigidGroups(const ChainDescription &description,
                       std::vector<CollisionSourceLink> *links) {
  std::vector<int> groups(links->size());
  std::iota(groups.begin(), groups.end(), 0);
  for (int index = 0; index < static_cast<int>(links->size()); ++index) {
    const auto &link = (*links)[index];
    if (link.parent_index == -1 ||
        !description.fixed_to_parent_by_name.at(link.name)) {
      continue;
    }
    const int child_group = GroupRepresentative(&groups, index);
    const int parent_group = GroupRepresentative(&groups, link.parent_index);
    groups[std::max(child_group, parent_group)] =
        std::min(child_group, parent_group);
  }
  for (int index = 0; index < static_cast<int>(links->size()); ++index) {
    (*links)[index].rigid_group = GroupRepresentative(&groups, index);
  }
}

} // namespace

std::vector<CollisionSourceLink>
BuildCollisionSourceLinks(const ChainDescription &description) {
  const auto &names = description.all_link_names;
  if (names.empty() ||
      names.size() > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    throw std::invalid_argument("collision source model needs a nonempty, "
                                "int-indexable all_link_names table");
  }
  std::unordered_map<std::string, int> index_by_name;
  auto links = SortedSourceLinks(names, &index_by_name);
  AssignSourceParents(description, index_by_name, &links);
  ValidateFixedParentMetadata(description);
  ValidateSingleRootedTree(links);
  AssignRigidGroups(description, &links);
  return links;
}

int ResolveCollisionSourceLink(const std::vector<CollisionSourceLink> &links,
                               const std::string &requested,
                               const std::string &parameter_name) {
  if (links.size() >
      static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    throw std::invalid_argument(parameter_name + ": source table too large for '" +
                                requested + "'");
  }
  std::vector<int> matches;
  std::vector<std::string> candidates;
  for (int index = 0; index < static_cast<int>(links.size()); ++index) {
    candidates.push_back(links[index].name);
    if (!requested.empty() && links[index].name == requested) {
      matches.push_back(index);
    }
  }
  if (matches.empty() && !requested.empty()) {
    const std::string suffix = "_" + requested;
    for (int index = 0; index < static_cast<int>(links.size()); ++index) {
      const auto &name = links[index].name;
      if (name.size() >= suffix.size() &&
          name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
        matches.push_back(index);
      }
    }
  }
  if (matches.size() == 1) {
    return matches.front();
  }
  const bool unknown = matches.empty();
  if (!unknown) {
    candidates.clear();
    for (const int index : matches) {
      candidates.push_back(links[index].name);
    }
  }
  throw std::invalid_argument(parameter_name + ": " +
                              (unknown ? "unknown" : "ambiguous") +
                              " collision source link '" + requested +
                              "'; candidates: " + CandidateNames(candidates));
}

CollisionRowIdentity DescribeCollisionRow(
    const FclCollisionRows &rows, const int row,
    const std::vector<CollisionSourceLink> &links,
    const std::vector<std::string> &obstacle_names) {
  const Eigen::Index count = rows.distances.size();
  if (row < 0 || row >= count) {
    throw std::out_of_range("collision row index out of range: " +
                            std::to_string(row));
  }
  ValidateIdentityShape(rows.is_self_collision, count, "is_self_collision", true);
  ValidateIdentityShape(rows.robot_source_link_indices, count,
                        "robot_source_link_indices");
  ValidateIdentityShape(rows.obstacle_source_link_indices, count,
                        "obstacle_source_link_indices");
  ValidateIdentityShape(rows.robot_link_indices, count, "robot_link_indices");
  ValidateIdentityShape(rows.obstacle_link_indices, count,
                        "obstacle_link_indices");
  ValidateIdentityShape(rows.obstacle_indices, count, "obstacle_indices");
  const int kind = rows.is_self_collision[row];
  if (kind < 0 || kind > 2) {
    throw std::invalid_argument("unknown collision row classification: " +
                                std::to_string(kind));
  }
  const int robot_source = RowSource(rows.robot_source_link_indices, row, links,
                                    "robot_source_link_indices");
  const int obstacle_source =
      RowSource(rows.obstacle_source_link_indices, row, links,
                "obstacle_source_link_indices");
  CollisionRowIdentity identity;
  identity.robot_link = robot_source >= 0
      ? links[robot_source].name
      : "link_" + std::to_string(
            LegacyIndex(rows.robot_link_indices, row, "robot_link_indices"));
  if (kind == 2) {
    if (obstacle_source != -1) {
      throw std::invalid_argument("ESDF row must not name an obstacle source link");
    }
    identity.obstacle_name = "esdf";
    identity.constraint_type = "esdf";
  } else if (kind == 1) {
    identity.obstacle_name = obstacle_source >= 0
        ? links[obstacle_source].name
        : "link_" + std::to_string(LegacyIndex(
              rows.obstacle_link_indices, row, "obstacle_link_indices"));
    identity.constraint_type = "self_collision";
  } else {
    identity.constraint_type = "collision";
    if (obstacle_source >= 0) {
      identity.obstacle_name = links[obstacle_source].name;
    } else {
      const int obstacle =
          LegacyIndex(rows.obstacle_indices, row, "obstacle_indices");
      identity.obstacle_name =
          static_cast<std::size_t>(obstacle) < obstacle_names.size() &&
                  !obstacle_names[obstacle].empty()
              ? obstacle_names[obstacle]
              : "obstacle_" + std::to_string(obstacle);
    }
  }
  return identity;
}

} // namespace policy_execution_guardrails::intel_peg