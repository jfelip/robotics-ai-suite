// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <opencv2/core.hpp>

#include "semantic_vision_ros/semantic_surflet_rejection_renderer.h"

namespace
{

sensor_msgs::msg::Image patch(
  const std::uint32_t width, const std::uint32_t height, const std::uint8_t value)
{
  sensor_msgs::msg::Image output;
  output.width = width;
  output.height = height;
  output.encoding = "mono8";
  output.step = width;
  output.data.assign(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), value);
  return output;
}

semantic_vision_msgs::msg::SemanticSurflet make_surflet()
{
  semantic_vision_msgs::msg::SemanticSurflet output;
  output.observation_id = 1U;
  output.class_id = 42;
  output.confidence = 0.8F;
  output.roi_x = 1;
  output.roi_y = 1;
  output.roi_width = 2U;
  output.roi_height = 2U;
  output.support_state_patch =
    patch(2U, 2U, semantic_vision_msgs::msg::SemanticSurflet::MISSING_DEPTH_UNRESOLVED);
  output.support_state_patch.data[0] =
    semantic_vision_msgs::msg::SemanticSurflet::ACCEPTED_MEASURED_DEPTH;
  output.support_state_patch.data[1] =
    semantic_vision_msgs::msg::SemanticSurflet::MEASURED_DEPTH_REJECTED_GRAPH_EROSION;
  output.support_state_patch.data[2] =
    semantic_vision_msgs::msg::SemanticSurflet::MEASURED_DEPTH_REJECTED_NON_DOMINANT_COMPONENT;
  output.support_state_patch.data[3] =
    semantic_vision_msgs::msg::SemanticSurflet::MISSING_DEPTH_ESTIMATED_DIAGNOSTIC;
  return output;
}

semantic_vision_msgs::msg::SemanticSurfletArray make_array()
{
  semantic_vision_msgs::msg::SemanticSurfletArray output;
  output.camera_info.width = 4U;
  output.camera_info.height = 4U;
  output.surflets.push_back(make_surflet());
  return output;
}

}  // namespace

TEST(SemanticSurfletRejectionRendererTest, LeavesOutsideRgbExactlyUnchanged)
{
  const cv::Mat source(4, 4, CV_8UC3, cv::Scalar(10, 20, 30));
  cv::Mat output = source.clone();
  semantic_vision::SemanticSurfletRejectionRenderStats stats;

  const semantic_vision::Status status = semantic_vision::SemanticSurfletRejectionRenderer().apply(
    make_array(), semantic_vision::StablePalette(),
    semantic_vision::SemanticSurfletRejectionRenderOptions(), output, stats);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(output.at<cv::Vec3b>(0, 0), source.at<cv::Vec3b>(0, 0));
  EXPECT_NE(output.at<cv::Vec3b>(1, 1), source.at<cv::Vec3b>(1, 1));
  EXPECT_EQ(stats.source_support_pixels, 4U);
  EXPECT_EQ(stats.accepted_pixels, 1U);
  EXPECT_EQ(stats.graph_rejected_pixels, 1U);
  EXPECT_EQ(stats.non_dominant_pixels, 1U);
  EXPECT_EQ(stats.imputed_pixels, 1U);
}

TEST(SemanticSurfletRejectionRendererTest, UsesExactDiagnosticColors)
{
  cv::Mat output(4, 4, CV_8UC3, cv::Scalar(0, 0, 0));
  semantic_vision::SemanticSurfletRejectionRenderOptions options;
  options.support_alpha = 1.0F;
  options.source_support_alpha = 0.0F;
  semantic_vision::SemanticSurfletRejectionRenderStats stats;

  ASSERT_TRUE(semantic_vision::SemanticSurfletRejectionRenderer()
                .apply(make_array(), semantic_vision::StablePalette(), options, output, stats)
                .is_ok());

  EXPECT_EQ(output.at<cv::Vec3b>(1, 2), cv::Vec3b(255U, 0U, 255U));
  EXPECT_EQ(output.at<cv::Vec3b>(2, 1), cv::Vec3b(255U, 128U, 0U));
  EXPECT_EQ(output.at<cv::Vec3b>(2, 2), cv::Vec3b(0U, 255U, 255U));
}

TEST(SemanticSurfletRejectionRendererTest, CountsSmallComponentRejections)
{
  semantic_vision_msgs::msg::SemanticSurfletArray array = make_array();
  array.surflets.front().support_state_patch.data.assign(
    4U, semantic_vision_msgs::msg::SemanticSurflet::MEASURED_DEPTH_REJECTED_COMPONENT_TOO_SMALL);
  cv::Mat output(4, 4, CV_8UC3, cv::Scalar(0, 0, 0));
  semantic_vision::SemanticSurfletRejectionRenderStats stats;

  ASSERT_TRUE(semantic_vision::SemanticSurfletRejectionRenderer()
                .apply(
                  array, semantic_vision::StablePalette(),
                  semantic_vision::SemanticSurfletRejectionRenderOptions(), output, stats)
                .is_ok());

  EXPECT_EQ(stats.component_too_small_pixels, 4U);
}

TEST(SemanticSurfletRejectionRendererTest, LeavesMissingDepthRgbUnchanged)
{
  semantic_vision_msgs::msg::SemanticSurfletArray array = make_array();
  array.surflets.front().support_state_patch.data.assign(
    4U, semantic_vision_msgs::msg::SemanticSurflet::MISSING_DEPTH_UNRESOLVED);
  const cv::Mat source(4, 4, CV_8UC3, cv::Scalar(10, 20, 30));
  cv::Mat output = source.clone();
  semantic_vision::SemanticSurfletRejectionRenderStats stats;

  ASSERT_TRUE(semantic_vision::SemanticSurfletRejectionRenderer()
                .apply(
                  array, semantic_vision::StablePalette(),
                  semantic_vision::SemanticSurfletRejectionRenderOptions(), output, stats)
                .is_ok());

  EXPECT_EQ(cv::norm(source, output, cv::NORM_INF), 0.0);
  EXPECT_EQ(stats.source_support_pixels, 4U);
}

TEST(SemanticSurfletRejectionRendererTest, ResolvesOverlapDeterministically)
{
  semantic_vision_msgs::msg::SemanticSurfletArray first = make_array();
  semantic_vision_msgs::msg::SemanticSurflet higher = make_surflet();
  higher.observation_id = 2U;
  higher.class_id = 45;
  higher.confidence = 0.9F;
  higher.support_state_patch.data.assign(
    4U, semantic_vision_msgs::msg::SemanticSurflet::ACCEPTED_MEASURED_DEPTH);
  first.surflets.push_back(higher);
  semantic_vision_msgs::msg::SemanticSurfletArray second = first;
  std::reverse(second.surflets.begin(), second.surflets.end());
  cv::Mat first_output(4, 4, CV_8UC3, cv::Scalar(10, 20, 30));
  cv::Mat second_output = first_output.clone();
  semantic_vision::SemanticSurfletRejectionRenderStats first_stats;
  semantic_vision::SemanticSurfletRejectionRenderStats second_stats;

  ASSERT_TRUE(semantic_vision::SemanticSurfletRejectionRenderer()
                .apply(
                  first, semantic_vision::StablePalette(),
                  semantic_vision::SemanticSurfletRejectionRenderOptions(), first_output,
                  first_stats)
                .is_ok());
  ASSERT_TRUE(semantic_vision::SemanticSurfletRejectionRenderer()
                .apply(
                  second, semantic_vision::StablePalette(),
                  semantic_vision::SemanticSurfletRejectionRenderOptions(), second_output,
                  second_stats)
                .is_ok());

  EXPECT_EQ(cv::norm(first_output, second_output, cv::NORM_INF), 0.0);
  EXPECT_EQ(first_stats.accepted_pixels, 4U);
  EXPECT_EQ(second_stats.accepted_pixels, 4U);
}
