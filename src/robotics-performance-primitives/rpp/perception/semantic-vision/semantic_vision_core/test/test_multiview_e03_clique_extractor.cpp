// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <string>
#include <vector>

#include "semantic_vision_core/multiview_e03_clique_extractor.h"

namespace semantic_vision
{
namespace
{

BaseFrameSemanticSurflet surflet(
  const std::string & camera_id, std::uint32_t observation_id, int class_id = 1,
  const std::string & class_name = "cup")
{
  BaseFrameSemanticSurflet value;
  value.identity.cohort_id = 17U;
  value.identity.camera_id = camera_id;
  value.identity.observation_id = observation_id;
  value.class_id = class_id;
  value.class_name = class_name;
  return value;
}

MultiviewSemanticCandidateEdge edge(
  std::size_t first, std::size_t second,
  MultiviewEdgeLevel level = MultiviewEdgeLevel::kE03ConvexHullContact)
{
  MultiviewSemanticCandidateEdge value;
  value.first_surflet = first;
  value.second_surflet = second;
  value.level = level;
  return value;
}

void add_complete_graph(std::size_t count, std::vector<MultiviewSemanticCandidateEdge> & edges)
{
  for (std::size_t first = 0U; first < count; ++first) {
    for (std::size_t second = first + 1U; second < count; ++second) {
      edges.push_back(edge(first, second));
    }
  }
}

std::vector<BaseFrameSemanticSurflet> make_surflets(std::size_t count)
{
  std::vector<BaseFrameSemanticSurflet> result;
  for (std::size_t index = 0U; index < count; ++index) {
    result.push_back(
      surflet("camera_" + std::to_string(index), static_cast<std::uint32_t>(100U + index)));
  }
  return result;
}

TEST(MultiviewE03CliqueExtractor, ExtractsTwoThreeAndFourMemberCliques)
{
  for (std::size_t size = 2U; size <= 4U; ++size) {
    const std::vector<BaseFrameSemanticSurflet> surflets = make_surflets(size);
    std::vector<MultiviewSemanticCandidateEdge> edges;
    add_complete_graph(size, edges);
    std::vector<MultiviewE03CliqueCandidate> output;

    const Status status = extract_multiview_e03_clique_candidates(surflets, edges, output);

    ASSERT_TRUE(status.is_ok()) << status.message();
    ASSERT_EQ(output.size(), 1U);
    EXPECT_EQ(output[0].member_indices.size(), size);
    EXPECT_FALSE(output[0].ambiguous);
    EXPECT_FALSE(output[0].singleton_unresolved);
    EXPECT_EQ(output[0].class_id, 1);
    EXPECT_EQ(output[0].class_name, "cup");
    ASSERT_EQ(output[0].display_hash.size(), 6U);
    EXPECT_TRUE(std::all_of(
      output[0].display_hash.begin(), output[0].display_hash.end(), [](unsigned char character) {
        return std::isdigit(character) || (character >= 'a' && character <= 'f');
      }));
    EXPECT_EQ(output[0].label, "cup_" + output[0].display_hash);
  }
}

TEST(MultiviewE03CliqueExtractor, ExtractsTransitiveThreeCameraComponent)
{
  const std::vector<BaseFrameSemanticSurflet> surflets = make_surflets(3U);
  const std::vector<MultiviewSemanticCandidateEdge> edges{edge(0U, 1U), edge(1U, 2U)};
  std::vector<MultiviewE03CliqueCandidate> output;

  const Status status = extract_multiview_e03_clique_candidates(surflets, edges, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_EQ(output.size(), 1U);
  EXPECT_EQ(output[0].member_indices, (std::vector<std::size_t>{0U, 1U, 2U}));
  EXPECT_FALSE(output[0].ambiguous);
  EXPECT_FALSE(output[0].singleton_unresolved);
  EXPECT_EQ(output[0].label, "cup_" + output[0].display_hash);
}

TEST(MultiviewE03CliqueExtractor, MarksDuplicateCameraComponentAmbiguous)
{
  const std::vector<BaseFrameSemanticSurflet> surflets{
    surflet("a", 1U), surflet("b", 2U), surflet("a", 3U)};
  const std::vector<MultiviewSemanticCandidateEdge> edges{edge(0U, 1U), edge(1U, 2U)};
  std::vector<MultiviewE03CliqueCandidate> output;

  const Status status = extract_multiview_e03_clique_candidates(surflets, edges, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_EQ(output.size(), 1U);
  EXPECT_TRUE(output[0].ambiguous);
  EXPECT_FALSE(output[0].singleton_unresolved);
  EXPECT_EQ(output[0].label, "unknown_cup_" + output[0].display_hash);
}

TEST(MultiviewE03CliqueExtractor, EmitsIgnoredAndUnmatchedSurfletsAsSingletons)
{
  const std::vector<BaseFrameSemanticSurflet> surflets = make_surflets(3U);
  const std::vector<MultiviewSemanticCandidateEdge> edges{
    edge(0U, 1U), edge(1U, 2U, MultiviewEdgeLevel::kE02ObbContact)};
  std::vector<MultiviewE03CliqueCandidate> output;

  const Status status = extract_multiview_e03_clique_candidates(surflets, edges, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_EQ(output.size(), 2U);
  const auto singleton = std::find_if(
    output.begin(), output.end(),
    [](const MultiviewE03CliqueCandidate & candidate) { return candidate.singleton_unresolved; });
  ASSERT_NE(singleton, output.end());
  EXPECT_EQ(singleton->member_indices, std::vector<std::size_t>{2U});
  EXPECT_FALSE(singleton->ambiguous);
  EXPECT_EQ(singleton->label, "unknown_cup_" + singleton->display_hash);
}

TEST(MultiviewE03CliqueExtractor, KeepsClassesInSeparateCandidates)
{
  const std::vector<BaseFrameSemanticSurflet> surflets{
    surflet("a", 1U, 1, "cup"), surflet("b", 2U, 1, "cup"), surflet("c", 3U, 2, "bottle"),
    surflet("d", 4U, 2, "bottle")};
  const std::vector<MultiviewSemanticCandidateEdge> edges{edge(0U, 1U), edge(2U, 3U)};
  std::vector<MultiviewE03CliqueCandidate> output;

  const Status status = extract_multiview_e03_clique_candidates(surflets, edges, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_EQ(output.size(), 2U);
  EXPECT_NE(output[0].class_id, output[1].class_id);
  EXPECT_NE(output[0].class_name, output[1].class_name);
}

TEST(MultiviewE03CliqueExtractor, IdentityAndOrderingIgnoreInputOrder)
{
  const std::vector<BaseFrameSemanticSurflet> first_surflets{
    surflet("b", 12U), surflet("a", 11U), surflet("d", 14U), surflet("c", 13U)};
  const std::vector<MultiviewSemanticCandidateEdge> first_edges{edge(0U, 1U), edge(2U, 3U)};
  const std::vector<BaseFrameSemanticSurflet> second_surflets{
    first_surflets[3], first_surflets[1], first_surflets[0], first_surflets[2]};
  const std::vector<MultiviewSemanticCandidateEdge> second_edges{edge(3U, 0U), edge(1U, 2U)};
  std::vector<MultiviewE03CliqueCandidate> first;
  std::vector<MultiviewE03CliqueCandidate> second;

  ASSERT_TRUE(extract_multiview_e03_clique_candidates(first_surflets, first_edges, first).is_ok());
  ASSERT_TRUE(
    extract_multiview_e03_clique_candidates(second_surflets, second_edges, second).is_ok());

  ASSERT_EQ(first.size(), second.size());
  for (std::size_t index = 0U; index < first.size(); ++index) {
    EXPECT_EQ(first[index].identity_hash, second[index].identity_hash);
    EXPECT_EQ(first[index].display_hash, second[index].display_hash);
    EXPECT_EQ(first[index].label, second[index].label);
  }
}

TEST(MultiviewE03CliqueExtractor, RejectsInvalidIndexAndSameCameraEdge)
{
  const std::vector<BaseFrameSemanticSurflet> surflets{surflet("a", 1U), surflet("a", 2U)};
  std::vector<MultiviewE03CliqueCandidate> output;

  const Status index_status =
    extract_multiview_e03_clique_candidates(surflets, {edge(0U, 2U)}, output);
  EXPECT_EQ(index_status.code(), StatusCode::kInvalidArgument);

  const Status camera_status =
    extract_multiview_e03_clique_candidates(surflets, {edge(0U, 1U)}, output);
  EXPECT_EQ(camera_status.code(), StatusCode::kInvalidArgument);
}

TEST(MultiviewE03CliqueExtractor, RejectsClassMismatchAndMarksCliqueAboveLimitAmbiguous)
{
  const std::vector<BaseFrameSemanticSurflet> mismatched{
    surflet("a", 1U, 1, "cup"), surflet("b", 2U, 2, "bottle")};
  std::vector<MultiviewE03CliqueCandidate> output;
  const Status class_status =
    extract_multiview_e03_clique_candidates(mismatched, {edge(0U, 1U)}, output);
  EXPECT_EQ(class_status.code(), StatusCode::kInvalidArgument);

  const std::vector<BaseFrameSemanticSurflet> surflets = make_surflets(5U);
  std::vector<MultiviewSemanticCandidateEdge> edges;
  add_complete_graph(5U, edges);
  const Status clique_status = extract_multiview_e03_clique_candidates(surflets, edges, output);
  ASSERT_TRUE(clique_status.is_ok()) << clique_status.message();
  ASSERT_EQ(output.size(), 1U);
  EXPECT_EQ(output[0].member_indices.size(), 5U);
  EXPECT_TRUE(output[0].ambiguous);
  EXPECT_FALSE(output[0].singleton_unresolved);
  EXPECT_EQ(output[0].label, "unknown_cup_" + output[0].display_hash);
}

TEST(MultiviewE03CliqueExtractor, PreservesValidComponentsBesideOversizedComponent)
{
  std::vector<BaseFrameSemanticSurflet> surflets = make_surflets(7U);
  surflets[5] = surflet("camera_valid_a", 105U);
  surflets[6] = surflet("camera_valid_b", 106U);
  std::vector<MultiviewSemanticCandidateEdge> edges;
  add_complete_graph(5U, edges);
  edges.push_back(edge(5U, 6U));
  std::vector<MultiviewE03CliqueCandidate> output;

  const Status status = extract_multiview_e03_clique_candidates(surflets, edges, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_EQ(output.size(), 2U);
  const auto oversized =
    std::find_if(output.begin(), output.end(), [](const MultiviewE03CliqueCandidate & candidate) {
      return candidate.member_indices.size() == 5U;
    });
  ASSERT_NE(oversized, output.end());
  EXPECT_TRUE(oversized->ambiguous);

  const auto valid =
    std::find_if(output.begin(), output.end(), [](const MultiviewE03CliqueCandidate & candidate) {
      return candidate.member_indices.size() == 2U;
    });
  ASSERT_NE(valid, output.end());
  EXPECT_FALSE(valid->ambiguous);
  EXPECT_FALSE(valid->singleton_unresolved);
}

}  // namespace
}  // namespace semantic_vision
