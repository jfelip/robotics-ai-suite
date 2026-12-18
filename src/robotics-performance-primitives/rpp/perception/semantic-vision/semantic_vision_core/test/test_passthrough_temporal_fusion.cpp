// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include "semantic_vision_core/passthrough_temporal_fusion.h"

namespace
{

semantic_vision::InstanceResult make_instance(int class_id, float x1, unsigned char mask_value)
{
  semantic_vision::InstanceResult instance;
  instance.detection.class_id = class_id;
  instance.detection.confidence = 0.75F;
  instance.source_box.x1 = x1;
  instance.source_box.y1 = 20.0F;
  instance.source_box.x2 = x1 + 30.0F;
  instance.source_box.y2 = 60.0F;
  instance.roi_x = static_cast<int>(x1);
  instance.roi_y = 20;
  instance.roi_mask = cv::Mat(40, 30, CV_8UC1, cv::Scalar(mask_value));
  return instance;
}

}  // namespace

TEST(PassthroughTemporalFusionTest, PreservesCurrentInstances)
{
  semantic_vision::InferenceResult inference;
  inference.instances.push_back(make_instance(41, 10.0F, 255U));
  inference.instances.push_back(make_instance(47, 80.0F, 128U));
  semantic_vision::TemporalFusionResult result;
  semantic_vision::PassthroughTemporalFusion fusion;

  const semantic_vision::Status status = fusion.update(inference, result);

  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_EQ(result.instances.size(), 2U);
  EXPECT_FALSE(result.stabilized);
  EXPECT_EQ(result.instances[0].source_index, 0U);
  EXPECT_EQ(result.instances[1].source_index, 1U);
  EXPECT_EQ(result.instances[0].track_id, 0);
  EXPECT_EQ(result.instances[1].track_id, 1);
  EXPECT_EQ(result.instances[0].age, 1);
  EXPECT_EQ(result.instances[0].missed_frames, 0);
  EXPECT_TRUE(result.instances[0].observed);
  EXPECT_EQ(result.instances[0].observed_class_id, 41);
  EXPECT_FLOAT_EQ(result.instances[0].observed_class_confidence, 0.75F);
  EXPECT_EQ(result.instances[0].stabilized_class_id, 41);
  EXPECT_FLOAT_EQ(result.instances[0].stabilized_class_confidence, 0.75F);
  EXPECT_EQ(result.instances[0].class_history_size, 1U);
  EXPECT_EQ(result.instances[0].instance.detection.class_id, 41);
  EXPECT_FLOAT_EQ(result.instances[1].instance.source_box.x1, 80.0F);
  EXPECT_EQ(result.instances[1].instance.roi_mask.at<unsigned char>(0, 0), 128U);
}

TEST(PassthroughTemporalFusionTest, ReplacesPreviousFrameAndResetsSafely)
{
  semantic_vision::PassthroughTemporalFusion fusion;
  semantic_vision::TemporalFusionResult result;
  semantic_vision::InferenceResult first;
  first.instances.push_back(make_instance(41, 10.0F, 255U));
  ASSERT_TRUE(fusion.update(first, result).is_ok());
  ASSERT_EQ(result.instances.size(), 1U);

  fusion.reset();
  semantic_vision::InferenceResult empty;
  ASSERT_TRUE(fusion.update(empty, result).is_ok());

  EXPECT_TRUE(result.instances.empty());
  EXPECT_FALSE(result.stabilized);
}
