// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include "semantic_vision_core/mask_eroder.h"

TEST(MaskEroderTest, ZeroPixelsPreservesMaskExactly)
{
  semantic_vision::InferenceResult result;
  semantic_vision::InstanceResult instance;
  instance.roi_mask = cv::Mat(9, 9, CV_8UC1, cv::Scalar(0));
  instance.roi_mask(cv::Rect(1, 1, 7, 7)).setTo(255);
  result.instances.push_back(instance);
  const cv::Mat original = instance.roi_mask.clone();

  const semantic_vision::Status status = semantic_vision::MaskEroder().apply(0, result);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(cv::countNonZero(result.instances[0].pre_erosion_roi_mask != original), 0);
  EXPECT_EQ(cv::countNonZero(result.instances[0].roi_mask != original), 0);
}

TEST(MaskEroderTest, OnePixelShrinksExternalBoundary)
{
  semantic_vision::InferenceResult result;
  semantic_vision::InstanceResult instance;
  instance.roi_mask = cv::Mat(9, 9, CV_8UC1, cv::Scalar(0));
  instance.roi_mask(cv::Rect(1, 1, 7, 7)).setTo(255);
  result.instances.push_back(instance);

  const semantic_vision::Status status = semantic_vision::MaskEroder().apply(1, result);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(cv::countNonZero(result.instances[0].pre_erosion_roi_mask), 49);
  EXPECT_EQ(cv::countNonZero(result.instances[0].roi_mask), 25);
  EXPECT_EQ(result.instances[0].roi_mask.at<unsigned char>(1, 4), 0);
  EXPECT_EQ(result.instances[0].roi_mask.at<unsigned char>(2, 4), 255);
}

TEST(MaskEroderTest, TreatsPixelsOutsideRoiAsBackground)
{
  semantic_vision::InferenceResult result;
  semantic_vision::InstanceResult instance;
  instance.roi_mask = cv::Mat(5, 5, CV_8UC1, cv::Scalar(255));
  result.instances.push_back(instance);

  const semantic_vision::Status status = semantic_vision::MaskEroder().apply(1, result);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(result.instances[0].roi_mask.at<unsigned char>(0, 2), 0);
  EXPECT_EQ(result.instances[0].roi_mask.at<unsigned char>(2, 2), 255);
}

TEST(MaskEroderTest, RejectsPixelsOutsideSupportedRange)
{
  semantic_vision::InferenceResult result;

  const semantic_vision::Status negative = semantic_vision::MaskEroder().apply(-1, result);
  const semantic_vision::Status excessive =
    semantic_vision::MaskEroder().apply(semantic_vision::kMaximumMaskErosionPixels + 1, result);

  EXPECT_FALSE(negative.is_ok());
  EXPECT_FALSE(excessive.is_ok());
  EXPECT_EQ(negative.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_EQ(excessive.code(), semantic_vision::StatusCode::kInvalidArgument);
}

TEST(MaskEroderTest, HandlesMultipleAndEmptyMasks)
{
  semantic_vision::InferenceResult result;
  semantic_vision::InstanceResult empty;
  semantic_vision::InstanceResult first;
  semantic_vision::InstanceResult second;
  first.roi_mask = cv::Mat(5, 5, CV_8UC1, cv::Scalar(255));
  second.roi_mask = cv::Mat(7, 7, CV_8UC1, cv::Scalar(255));
  result.instances = {empty, first, second};

  const semantic_vision::Status status = semantic_vision::MaskEroder().apply(1, result);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_TRUE(result.instances[0].roi_mask.empty());
  EXPECT_EQ(cv::countNonZero(result.instances[1].roi_mask), 9);
  EXPECT_EQ(cv::countNonZero(result.instances[2].roi_mask), 25);
}

TEST(MaskEroderTest, RejectsNonBinaryMaskStorageType)
{
  semantic_vision::InferenceResult result;
  semantic_vision::InstanceResult instance;
  instance.roi_mask = cv::Mat(5, 5, CV_32FC1, cv::Scalar(1.0F));
  result.instances.push_back(instance);

  const semantic_vision::Status status = semantic_vision::MaskEroder().apply(1, result);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
}
