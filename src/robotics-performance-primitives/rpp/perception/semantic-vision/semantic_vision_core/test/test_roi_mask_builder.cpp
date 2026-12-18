// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include "semantic_vision_core/roi_mask_builder.h"

namespace
{

semantic_vision::LetterboxInfo make_letterbox()
{
  semantic_vision::LetterboxInfo letterbox;
  letterbox.source_width = 8;
  letterbox.source_height = 4;
  letterbox.model_width = 4;
  letterbox.model_height = 4;
  letterbox.resized_width = 4;
  letterbox.resized_height = 2;
  letterbox.pad_left = 0;
  letterbox.pad_top = 1;
  letterbox.scale = 0.5F;
  return letterbox;
}

semantic_vision::ProbabilityMask make_probability(float value)
{
  semantic_vision::ProbabilityMask probability;
  probability.width = 1;
  probability.height = 1;
  probability.model_width = 4;
  probability.model_height = 4;
  probability.data = {value};
  return probability;
}

semantic_vision::SourceBox make_source_box()
{
  semantic_vision::SourceBox box;
  box.x1 = 1.2F;
  box.y1 = 0.5F;
  box.x2 = 6.1F;
  box.y2 = 3.4F;
  return box;
}

}  // namespace

TEST(RoiMaskBuilderTest, CreatesCompactSourceCoordinateMask)
{
  const semantic_vision::RoiMaskBuilder builder;
  semantic_vision::RoiMask roi;

  const semantic_vision::Status status =
    builder.build(make_probability(0.9F), make_letterbox(), make_source_box(), 0.5F, roi);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(roi.x, 1);
  EXPECT_EQ(roi.y, 0);
  EXPECT_EQ(roi.mask.type(), CV_8UC1);
  EXPECT_EQ(roi.mask.cols, 6);
  EXPECT_EQ(roi.mask.rows, 4);
  EXPECT_EQ(cv::countNonZero(roi.mask), 24);
}

TEST(RoiMaskBuilderTest, ThresholdsAfterProbabilityResize)
{
  const semantic_vision::RoiMaskBuilder builder;
  semantic_vision::RoiMask roi;

  const semantic_vision::Status status =
    builder.build(make_probability(0.4F), make_letterbox(), make_source_box(), 0.5F, roi);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(cv::countNonZero(roi.mask), 0);
}

TEST(RoiMaskBuilderTest, RejectsInvalidThreshold)
{
  const semantic_vision::RoiMaskBuilder builder;
  semantic_vision::RoiMask roi;

  const semantic_vision::Status status =
    builder.build(make_probability(0.9F), make_letterbox(), make_source_box(), 0.0F, roi);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_TRUE(roi.mask.empty());
}

TEST(RoiMaskBuilderTest, RestoresToSameSourceRoiAtAllTensorSizes)
{
  const int tensor_sizes[] = {320, 640, 1280};
  const int resized_heights[] = {180, 360, 720};
  const int pad_tops[] = {70, 140, 280};
  semantic_vision::SourceBox box;
  box.x1 = 100.2F;
  box.y1 = 50.4F;
  box.x2 = 400.7F;
  box.y2 = 300.1F;
  const semantic_vision::RoiMaskBuilder builder;

  for (int index = 0; index < 3; ++index) {
    semantic_vision::LetterboxInfo letterbox;
    letterbox.source_width = 1280;
    letterbox.source_height = 720;
    letterbox.model_width = tensor_sizes[index];
    letterbox.model_height = tensor_sizes[index];
    letterbox.resized_width = tensor_sizes[index];
    letterbox.resized_height = resized_heights[index];
    letterbox.pad_left = 0;
    letterbox.pad_top = pad_tops[index];
    letterbox.scale = static_cast<float>(tensor_sizes[index]) / 1280.0F;
    semantic_vision::ProbabilityMask probability;
    probability.width = 1;
    probability.height = 1;
    probability.model_width = tensor_sizes[index];
    probability.model_height = tensor_sizes[index];
    probability.data = {0.9F};
    semantic_vision::RoiMask roi;

    const semantic_vision::Status status = builder.build(probability, letterbox, box, 0.5F, roi);

    ASSERT_TRUE(status.is_ok()) << status.message();
    EXPECT_EQ(roi.x, 100);
    EXPECT_EQ(roi.y, 50);
    EXPECT_EQ(roi.mask.cols, 301);
    EXPECT_EQ(roi.mask.rows, 251);
    EXPECT_EQ(cv::countNonZero(roi.mask), 301 * 251);
  }
}
