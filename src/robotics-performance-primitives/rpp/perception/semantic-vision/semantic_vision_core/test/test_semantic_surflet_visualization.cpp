// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "semantic_vision_core/semantic_surflet_visualization.h"

TEST(SemanticSurfletVisualizationTest, UsesFixedPcaAxisLength)
{
  semantic_vision::SemanticSurfletVisualizationStyle style;

  EXPECT_NEAR(style.axis_length_m, 0.045, 1.0e-9);
  EXPECT_TRUE(style.validate().is_ok());
}

TEST(SemanticSurfletVisualizationTest, UsesContainmentAabbColorGrammar)
{
  const semantic_vision::SemanticSurfletVisualColor contained =
    semantic_vision::containment_aabb_color(
      semantic_vision::SourceImageContainment::kFullyContained, false);
  const semantic_vision::SemanticSurfletVisualColor near = semantic_vision::containment_aabb_color(
    semantic_vision::SourceImageContainment::kNearBorder, false);
  const semantic_vision::SemanticSurfletVisualColor clipped =
    semantic_vision::containment_aabb_color(
      semantic_vision::SourceImageContainment::kClipped, false);
  const semantic_vision::SemanticSurfletVisualColor too_small =
    semantic_vision::containment_aabb_color(
      semantic_vision::SourceImageContainment::kClipped, true);
  const semantic_vision::SemanticSurfletVisualColor unknown =
    semantic_vision::containment_aabb_color(
      semantic_vision::SourceImageContainment::kUnknown, false);

  EXPECT_FLOAT_EQ(contained.red, 0.10F);
  EXPECT_FLOAT_EQ(contained.green, 1.0F);
  EXPECT_FLOAT_EQ(contained.blue, 0.15F);
  EXPECT_FLOAT_EQ(near.red, 1.0F);
  EXPECT_FLOAT_EQ(near.green, 0.78F);
  EXPECT_FLOAT_EQ(near.blue, 0.0F);
  EXPECT_FLOAT_EQ(clipped.red, 1.0F);
  EXPECT_FLOAT_EQ(clipped.green, 0.08F);
  EXPECT_FLOAT_EQ(clipped.blue, 0.08F);
  EXPECT_FLOAT_EQ(unknown.red, 1.0F);
  EXPECT_FLOAT_EQ(unknown.green, 1.0F);
  EXPECT_FLOAT_EQ(unknown.blue, 1.0F);
  EXPECT_FLOAT_EQ(too_small.red, 0.65F);
  EXPECT_FLOAT_EQ(too_small.alpha, 0.18F);
  EXPECT_NEAR(contained.alpha, 0.50F, 1.0e-6F);
}

TEST(SemanticSurfletVisualizationTest, ScalesPcaAxisLineWidth)
{
  EXPECT_NEAR(semantic_vision::compute_pca_axis_line_width(0.004, 0.25), 0.001, 1.0e-9);
}

TEST(SemanticSurfletVisualizationTest, BuildsDashedRaySegments)
{
  std::vector<semantic_vision::SemanticSurfletVisualPoint> points;
  semantic_vision::append_dashed_line_segments(points, 0.0, 0.0, 0.0, 0.2, 0.0, 0.0, 0.05, 0.03);

  EXPECT_GE(points.size(), 4U);
  EXPECT_NEAR(points.front().x, 0.0, 1.0e-9);
  EXPECT_GT(points[1].x, points[0].x);
}

TEST(SemanticSurfletVisualizationTest, UsesCleanAcceptedAabbDashPattern)
{
  semantic_vision::SemanticSurfletVisualizationStyle style;
  std::vector<semantic_vision::SemanticSurfletVisualPoint> points;

  semantic_vision::append_dashed_line_segments(
    points, 0.0, 0.0, 0.0, 0.05, 0.0, 0.0, style.accepted_aabb_dash_length_m,
    style.accepted_aabb_gap_length_m);

  EXPECT_NEAR(style.accepted_aabb_dash_length_m, 0.002, 1.0e-12);
  EXPECT_NEAR(style.accepted_aabb_gap_length_m, 0.001, 1.0e-12);
  EXPECT_EQ(points.size(), 34U);
  EXPECT_NEAR(points[1].x - points[0].x, 0.002, 1.0e-12);
  EXPECT_NEAR(points[2].x - points[1].x, 0.001, 1.0e-12);
}

TEST(SemanticSurfletVisualizationTest, KeepsSurfletEndpointVisible)
{
  std::vector<semantic_vision::SemanticSurfletVisualPoint> points;
  semantic_vision::append_dashed_line_segments(points, 0.03, 0.0, 0.0, 0.0, 0.0, 0.0, 0.01, 0.005);

  ASSERT_GE(points.size(), 2U);
  EXPECT_NEAR(points.front().x, 0.03, 1.0e-9);
  EXPECT_NEAR(points[1].x, 0.02, 1.0e-9);
}

TEST(SemanticSurfletVisualizationTest, RejectsInvalidMarkerLifetime)
{
  semantic_vision::SemanticSurfletVisualizationStyle style;
  style.marker_lifetime_s = 6.0;

  const semantic_vision::Status status = style.validate();

  EXPECT_FALSE(status.is_ok());
}

TEST(SemanticSurfletVisualizationTest, BoundedQueueRejectsAtCapacity)
{
  EXPECT_TRUE(semantic_vision::push_bounded_queue(31U, 32U));
  EXPECT_FALSE(semantic_vision::push_bounded_queue(32U, 32U));
}
