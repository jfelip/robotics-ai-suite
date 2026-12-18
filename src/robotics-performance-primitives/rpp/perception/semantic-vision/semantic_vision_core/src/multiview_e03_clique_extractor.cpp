// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/multiview_e03_clique_extractor.h"

#include <algorithm>
#include <iomanip>
#include <set>
#include <sstream>
#include <tuple>
#include <utility>

namespace semantic_vision
{
namespace
{

using IndexSet = std::set<std::size_t>;
using IdentityKey = std::tuple<std::uint64_t, std::string, std::uint32_t>;

std::vector<IdentityKey> candidate_identity(
  const std::vector<std::size_t> & members, const std::vector<BaseFrameSemanticSurflet> & surflets)
{
  std::vector<IdentityKey> identity;
  identity.reserve(members.size());
  for (const std::size_t member : members) {
    identity.emplace_back(
      surflets[member].identity.cohort_id, surflets[member].identity.camera_id,
      surflets[member].identity.observation_id);
  }
  std::sort(identity.begin(), identity.end());
  return identity;
}

void hash_byte(std::uint8_t value, std::uint32_t & hash)
{
  hash ^= value;
  hash *= 16777619U;
}

void hash_uint32(std::uint32_t value, std::uint32_t & hash)
{
  for (unsigned int shift = 0U; shift < 32U; shift += 8U) {
    hash_byte(static_cast<std::uint8_t>((value >> shift) & 0xffU), hash);
  }
}

void hash_uint64(std::uint64_t value, std::uint32_t & hash)
{
  for (unsigned int shift = 0U; shift < 64U; shift += 8U) {
    hash_byte(static_cast<std::uint8_t>((value >> shift) & 0xffU), hash);
  }
}

std::uint32_t identity_hash(const std::vector<IdentityKey> & identity)
{
  std::uint32_t hash = 2166136261U;
  for (const IdentityKey & member : identity) {
    hash_uint64(std::get<0>(member), hash);
    const std::string & camera_id = std::get<1>(member);
    hash_uint32(static_cast<std::uint32_t>(camera_id.size()), hash);
    for (const unsigned char character : camera_id) {
      hash_byte(character, hash);
    }
    hash_uint32(std::get<2>(member), hash);
  }
  return hash;
}

std::string display_hash(std::uint32_t hash)
{
  std::ostringstream stream;
  stream << std::hex << std::nouppercase << std::setfill('0') << std::setw(6)
         << (hash & 0x00ffffffU);
  return stream.str();
}

Status validate_component(
  const std::vector<std::size_t> & members, const std::vector<BaseFrameSemanticSurflet> & surflets,
  bool & duplicate_camera, bool & oversized)
{
  oversized = members.size() > 4U;
  const BaseFrameSemanticSurflet & first = surflets[members.front()];
  std::set<std::string> cameras;
  duplicate_camera = false;
  for (const std::size_t member : members) {
    const BaseFrameSemanticSurflet & surflet = surflets[member];
    if (surflet.class_id != first.class_id || surflet.class_name != first.class_name) {
      return Status::error(
        StatusCode::kInvalidArgument, "E03 component has inconsistent semantic classes");
    }
    if (!cameras.insert(surflet.identity.camera_id).second) {
      duplicate_camera = true;
    }
  }
  return Status::ok();
}

}  // namespace

Status extract_multiview_e03_clique_candidates(
  const std::vector<BaseFrameSemanticSurflet> & surflets,
  const std::vector<MultiviewSemanticCandidateEdge> & edges,
  std::vector<MultiviewE03CliqueCandidate> & output)
{
  output.clear();
  std::vector<IndexSet> adjacency(surflets.size());
  for (const MultiviewSemanticCandidateEdge & edge : edges) {
    if (edge.first_surflet >= surflets.size() || edge.second_surflet >= surflets.size()) {
      return Status::error(
        StatusCode::kInvalidArgument, "candidate edge references an out-of-range surflet index");
    }
    if (edge.level != MultiviewEdgeLevel::kE03ConvexHullContact) {
      continue;
    }
    if (edge.first_surflet == edge.second_surflet) {
      return Status::error(StatusCode::kInvalidArgument, "E03 edge is a self edge");
    }
    const BaseFrameSemanticSurflet & first = surflets[edge.first_surflet];
    const BaseFrameSemanticSurflet & second = surflets[edge.second_surflet];
    if (first.identity.camera_id == second.identity.camera_id) {
      return Status::error(
        StatusCode::kInvalidArgument, "E03 edge connects surflets from the same camera");
    }
    if (first.class_id != second.class_id || first.class_name != second.class_name) {
      return Status::error(
        StatusCode::kInvalidArgument,
        "E03 edge connects surflets with inconsistent semantic classes");
    }
    adjacency[edge.first_surflet].insert(edge.second_surflet);
    adjacency[edge.second_surflet].insert(edge.first_surflet);
  }

  std::vector<MultiviewE03CliqueCandidate> result;
  result.reserve(surflets.size());
  std::vector<bool> visited(surflets.size(), false);
  for (std::size_t index = 0U; index < surflets.size(); ++index) {
    if (visited[index]) {
      continue;
    }
    std::vector<std::size_t> component;
    std::vector<std::size_t> frontier{index};
    visited[index] = true;
    while (!frontier.empty()) {
      const std::size_t member = frontier.back();
      frontier.pop_back();
      component.push_back(member);
      for (const std::size_t neighbor : adjacency[member]) {
        if (!visited[neighbor]) {
          visited[neighbor] = true;
          frontier.push_back(neighbor);
        }
      }
    }
    std::sort(component.begin(), component.end());
    bool duplicate_camera = false;
    bool oversized = false;
    const Status validation_status =
      validate_component(component, surflets, duplicate_camera, oversized);
    if (!validation_status.is_ok()) {
      return validation_status;
    }
    MultiviewE03CliqueCandidate candidate;
    candidate.member_indices = std::move(component);
    candidate.singleton_unresolved = candidate.member_indices.size() == 1U;
    candidate.ambiguous = duplicate_camera || oversized;
    candidate.class_id = surflets[candidate.member_indices.front()].class_id;
    candidate.class_name = surflets[candidate.member_indices.front()].class_name;
    result.push_back(std::move(candidate));
  }

  for (MultiviewE03CliqueCandidate & candidate : result) {
    const std::vector<IdentityKey> identity =
      candidate_identity(candidate.member_indices, surflets);
    candidate.identity_hash = identity_hash(identity);
    candidate.display_hash = display_hash(candidate.identity_hash);
    const std::string prefix =
      (candidate.ambiguous || candidate.singleton_unresolved) ? "unknown_" : "";
    candidate.label = prefix + candidate.class_name + "_" + candidate.display_hash;
  }

  std::sort(
    result.begin(), result.end(),
    [&surflets](
      const MultiviewE03CliqueCandidate & left, const MultiviewE03CliqueCandidate & right) {
      const std::vector<IdentityKey> left_identity =
        candidate_identity(left.member_indices, surflets);
      const std::vector<IdentityKey> right_identity =
        candidate_identity(right.member_indices, surflets);
      if (left_identity != right_identity) {
        return left_identity < right_identity;
      }
      return left.member_indices < right.member_indices;
    });
  output.swap(result);
  return Status::ok();
}

}  // namespace semantic_vision
