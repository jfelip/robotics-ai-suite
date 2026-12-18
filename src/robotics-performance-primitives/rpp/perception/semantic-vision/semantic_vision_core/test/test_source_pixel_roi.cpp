// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <limits>
#include <opencv2/core.hpp>
#include <vector>

#include "semantic_vision_core/source_pixel_roi.h"

TEST(SourcePixelRoiTest, UsesClippedHalfOpenFloorCeilBounds)
{
  semantic_vision::SourceBox box;
  box.x1 = 10.2F;
  box.y1 = -0.4F;
  box.x2 = 31.1F;
  box.y2 = 20.01F;
  semantic_vision::SourcePixelRoi roi;

  const semantic_vision::Status status = semantic_vision::make_source_pixel_roi(box, 30, 20, roi);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(roi.x, 10);
  EXPECT_EQ(roi.y, 0);
  EXPECT_EQ(roi.width, 20);
  EXPECT_EQ(roi.height, 20);
}

TEST(SourcePixelRoiTest, PreservesExactFullImageBounds)
{
  semantic_vision::SourceBox box;
  box.x1 = 0.0F;
  box.y1 = 0.0F;
  box.x2 = 1280.0F;
  box.y2 = 720.0F;
  semantic_vision::SourcePixelRoi roi;

  const semantic_vision::Status status =
    semantic_vision::make_source_pixel_roi(box, 1280, 720, roi);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(roi.x, 0);
  EXPECT_EQ(roi.y, 0);
  EXPECT_EQ(roi.width, 1280);
  EXPECT_EQ(roi.height, 720);
}

TEST(SourcePixelRoiTest, RejectsInvalidOrOutOfImageBoxes)
{
  semantic_vision::SourcePixelRoi roi;
  semantic_vision::SourceBox invalid_order;
  invalid_order.x1 = 4.0F;
  invalid_order.y1 = 3.0F;
  invalid_order.x2 = 4.0F;
  invalid_order.y2 = 8.0F;
  semantic_vision::SourceBox non_finite;
  non_finite.x1 = std::numeric_limits<float>::quiet_NaN();
  non_finite.y1 = 0.0F;
  non_finite.x2 = 2.0F;
  non_finite.y2 = 2.0F;
  semantic_vision::SourceBox outside;
  outside.x1 = -5.0F;
  outside.y1 = 2.0F;
  outside.x2 = -1.0F;
  outside.y2 = 8.0F;

  const semantic_vision::Status order_status =
    semantic_vision::make_source_pixel_roi(invalid_order, 30, 20, roi);
  const semantic_vision::Status finite_status =
    semantic_vision::make_source_pixel_roi(non_finite, 30, 20, roi);
  const semantic_vision::Status outside_status =
    semantic_vision::make_source_pixel_roi(outside, 30, 20, roi);

  EXPECT_EQ(order_status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_EQ(finite_status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_EQ(outside_status.code(), semantic_vision::StatusCode::kNotFound);
  EXPECT_EQ(roi.width, 0);
  EXPECT_EQ(roi.height, 0);
}

TEST(SourcePixelRoiTest, RejectsInvalidSourceDimensions)
{
  semantic_vision::SourceBox box;
  box.x1 = 0.0F;
  box.y1 = 0.0F;
  box.x2 = 2.0F;
  box.y2 = 2.0F;
  semantic_vision::SourcePixelRoi roi;

  const semantic_vision::Status status = semantic_vision::make_source_pixel_roi(box, 0, 20, roi);

  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
}

TEST(SourcePixelRoiTest, ClassifiesMaskContainmentFromSourcePixels)
{
  semantic_vision::SourcePixelRoi roi;
  roi.x = 5;
  roi.y = 5;
  roi.width = 10;
  roi.height = 10;
  cv::Mat mask = cv::Mat::zeros(10, 10, CV_8UC1);
  semantic_vision::SourceMaskContainment result;

  mask(cv::Rect(4, 4, 2, 2)).setTo(255);
  ASSERT_TRUE(
    semantic_vision::measure_source_mask_containment(mask, roi, 20, 20, 3, result).is_ok());
  EXPECT_EQ(result.containment, semantic_vision::SourceImageContainment::kFullyContained);
  EXPECT_EQ(result.minimum_border_distance_pixels, 9);

  mask.setTo(0);
  roi.x = 1;
  mask(cv::Rect(2, 4, 2, 2)).setTo(255);
  ASSERT_TRUE(
    semantic_vision::measure_source_mask_containment(mask, roi, 20, 20, 3, result).is_ok());
  EXPECT_EQ(result.containment, semantic_vision::SourceImageContainment::kNearBorder);
  EXPECT_EQ(result.minimum_border_distance_pixels, 3);

  mask.setTo(0);
  roi.x = 0;
  mask(cv::Rect(2, 4, 2, 2)).setTo(255);
  ASSERT_TRUE(
    semantic_vision::measure_source_mask_containment(mask, roi, 20, 20, 3, result).is_ok());
  EXPECT_EQ(result.containment, semantic_vision::SourceImageContainment::kNearBorder);
  EXPECT_EQ(result.minimum_border_distance_pixels, 2);

  mask.setTo(0);
  mask(cv::Rect(0, 4, 2, 2)).setTo(255);
  ASSERT_TRUE(
    semantic_vision::measure_source_mask_containment(mask, roi, 20, 20, 3, result).is_ok());
  EXPECT_EQ(result.containment, semantic_vision::SourceImageContainment::kClipped);
  EXPECT_EQ(result.minimum_border_distance_pixels, 0);
}

TEST(SourcePixelRoiTest, PreErosionContainmentIgnoresErodedSupport)
{
  const semantic_vision::SourcePixelRoi roi{0, 4, 8, 8};
  cv::Mat pre_erosion = cv::Mat::zeros(8, 8, CV_8UC1);
  pre_erosion(cv::Rect(0, 1, 6, 6)).setTo(255);
  cv::Mat eroded = cv::Mat::zeros(8, 8, CV_8UC1);
  eroded(cv::Rect(2, 3, 2, 2)).setTo(255);
  semantic_vision::SourceMaskContainment before;
  semantic_vision::SourceMaskContainment after;
  semantic_vision::SourceMaskContainment wrong_input;

  ASSERT_TRUE(
    semantic_vision::measure_source_mask_containment(pre_erosion, roi, 20, 20, 3, before).is_ok());
  ASSERT_TRUE(
    semantic_vision::measure_source_mask_containment(eroded, roi, 20, 20, 3, wrong_input).is_ok());
  ASSERT_TRUE(
    semantic_vision::measure_source_mask_containment(pre_erosion, roi, 20, 20, 3, after).is_ok());

  EXPECT_EQ(before.containment, semantic_vision::SourceImageContainment::kClipped);
  EXPECT_EQ(before.minimum_border_distance_pixels, 0);
  EXPECT_EQ(after.containment, before.containment);
  EXPECT_EQ(after.minimum_border_distance_pixels, before.minimum_border_distance_pixels);
  EXPECT_NE(wrong_input.containment, before.containment);
}

TEST(SourcePixelRoiTest, CompactMasksReconstructBitExactlyAtAllResolutions)
{
  const std::vector<cv::Size> source_sizes{
    cv::Size(320, 180), cv::Size(640, 360), cv::Size(1280, 720)};
  for (const cv::Size & source_size : source_sizes) {
    semantic_vision::SourceBox box;
    box.x1 = 3.25F;
    box.y1 = 5.75F;
    box.x2 = static_cast<float>(source_size.width) - 1.25F;
    box.y2 = static_cast<float>(source_size.height) - 2.5F;
    semantic_vision::SourcePixelRoi roi;
    ASSERT_TRUE(
      semantic_vision::make_source_pixel_roi(box, source_size.width, source_size.height, roi)
        .is_ok());
    cv::Mat compact = cv::Mat::zeros(roi.height, roi.width, CV_8UC1);
    compact.at<std::uint8_t>(0, 0) = 255U;
    compact.at<std::uint8_t>(roi.height - 1, roi.width - 1) = 127U;
    cv::Mat reconstructed;

    ASSERT_TRUE(semantic_vision::expand_compact_source_mask(
                  compact, roi, source_size.width, source_size.height, reconstructed)
                  .is_ok());

    ASSERT_EQ(reconstructed.size(), source_size);
    EXPECT_EQ(reconstructed.at<std::uint8_t>(roi.y, roi.x), 255U);
    EXPECT_EQ(reconstructed.at<std::uint8_t>(roi.y + roi.height - 1, roi.x + roi.width - 1), 127U);
    EXPECT_EQ(cv::countNonZero(reconstructed != 0), 2);
  }
}

TEST(SourcePixelRoiTest, CompactMasksPreserveEdgeAndOverlapPlacement)
{
  const cv::Size source_size(9, 7);
  semantic_vision::SourcePixelRoi first{0, 0, 5, 3};
  semantic_vision::SourcePixelRoi second{3, 2, 6, 5};
  const cv::Mat first_mask(3, 5, CV_8UC1, cv::Scalar(255));
  const cv::Mat second_mask(5, 6, CV_8UC1, cv::Scalar(127));
  cv::Mat first_full;
  cv::Mat second_full;

  ASSERT_TRUE(semantic_vision::expand_compact_source_mask(
                first_mask, first, source_size.width, source_size.height, first_full)
                .is_ok());
  ASSERT_TRUE(semantic_vision::expand_compact_source_mask(
                second_mask, second, source_size.width, source_size.height, second_full)
                .is_ok());

  EXPECT_EQ(first_full.at<std::uint8_t>(0, 0), 255U);
  EXPECT_EQ(second_full.at<std::uint8_t>(6, 8), 127U);
  EXPECT_EQ(first_full.at<std::uint8_t>(2, 3), 255U);
  EXPECT_EQ(second_full.at<std::uint8_t>(2, 3), 127U);
}
