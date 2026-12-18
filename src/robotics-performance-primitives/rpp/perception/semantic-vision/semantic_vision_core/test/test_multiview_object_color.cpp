// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cstdint>
#include <string>

#include "semantic_vision_core/multiview_object_color.h"

namespace semantic_vision
{
namespace
{

MultiviewObjectHypothesis colored(std::uint8_t r, std::uint8_t g, std::uint8_t b)
{
  MultiviewObjectHypothesis hypothesis;
  for (int index = 0; index < 5; ++index) {
    MultiviewHypothesisPoint point;
    point.sample.rgb = cv::Vec3b(r, g, b);
    hypothesis.pooled_points.push_back(point);
  }
  return hypothesis;
}

TEST(MultiviewObjectColorTest, NamesRepresentativeColors)
{
  struct Example
  {
    cv::Vec3b rgb;
    std::string name;
  };
  const Example examples[] = {
    {cv::Vec3b(220, 20, 20), "red"},     {cv::Vec3b(20, 200, 40), "green"},
    {cv::Vec3b(20, 40, 220), "blue"},    {cv::Vec3b(128, 128, 128), "gray"},
    {cv::Vec3b(245, 245, 245), "white"}, {cv::Vec3b(20, 20, 20), "black"},
    {cv::Vec3b(120, 70, 20), "brown"},
  };
  for (const Example & example : examples) {
    MultiviewObjectColor output;
    const Status status = characterize_multiview_object_color(
      colored(example.rgb[0], example.rgb[1], example.rgb[2]), output);
    ASSERT_TRUE(status.is_ok());
    EXPECT_EQ(output.name, example.name);
    EXPECT_EQ(output.sample_count, 5U);
  }
}

TEST(MultiviewObjectColorTest, UsesMedianAndReportsUnknownWithoutSamples)
{
  MultiviewObjectHypothesis hypothesis = colored(220, 20, 20);
  hypothesis.pooled_points[0].sample.rgb = cv::Vec3b(0, 255, 0);
  MultiviewObjectColor output;
  ASSERT_TRUE(characterize_multiview_object_color(hypothesis, output).is_ok());
  EXPECT_EQ(output.name, "red");
  EXPECT_EQ(output.rgb, cv::Vec3b(220, 20, 20));

  ASSERT_TRUE(characterize_multiview_object_color(MultiviewObjectHypothesis(), output).is_ok());
  EXPECT_EQ(output.name, "unknown");
  EXPECT_EQ(output.confidence, 0.0F);
}

}  // namespace
}  // namespace semantic_vision
