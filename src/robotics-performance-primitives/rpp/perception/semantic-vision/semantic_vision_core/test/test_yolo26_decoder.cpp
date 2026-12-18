// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "semantic_vision_core/yolo26_decoder.h"

namespace
{

semantic_vision::RawTensor make_detection_tensor()
{
  semantic_vision::RawTensor tensor;
  tensor.name = "detections";
  tensor.shape = {1U, 300U, 38U};
  tensor.data.assign(300U * 38U, 0.0F);
  return tensor;
}

}  // namespace

TEST(Yolo26DecoderTest, DecodesAcceptedCandidateAndMaskCoefficients)
{
  semantic_vision::RawTensor tensor = make_detection_tensor();
  float * row = tensor.data.data();
  row[0] = 10.0F;
  row[1] = 20.0F;
  row[2] = 110.0F;
  row[3] = 220.0F;
  row[4] = 0.75F;
  row[5] = 2.6F;
  for (std::size_t index = 0; index < 32U; ++index) {
    row[6U + index] = static_cast<float>(index) * 0.1F;
  }

  semantic_vision::Yolo26Decoder decoder;
  std::vector<semantic_vision::DetectionCandidate> candidates;
  const semantic_vision::Status status = decoder.decode(tensor, 0.25F, 80, candidates);

  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_EQ(candidates.size(), 1U);
  EXPECT_FLOAT_EQ(candidates[0].x1, 10.0F);
  EXPECT_FLOAT_EQ(candidates[0].y1, 20.0F);
  EXPECT_FLOAT_EQ(candidates[0].x2, 110.0F);
  EXPECT_FLOAT_EQ(candidates[0].y2, 220.0F);
  EXPECT_FLOAT_EQ(candidates[0].confidence, 0.75F);
  EXPECT_EQ(candidates[0].class_id, 3);
  EXPECT_FLOAT_EQ(candidates[0].mask_coefficients[31], 3.1F);
}

TEST(Yolo26DecoderTest, FiltersCandidatesBelowThreshold)
{
  semantic_vision::RawTensor tensor = make_detection_tensor();
  tensor.data[4] = 0.249F;

  semantic_vision::Yolo26Decoder decoder;
  std::vector<semantic_vision::DetectionCandidate> candidates;
  const semantic_vision::Status status = decoder.decode(tensor, 0.25F, 80, candidates);

  EXPECT_TRUE(status.is_ok()) << status.message();
  EXPECT_TRUE(candidates.empty());
}

TEST(Yolo26DecoderTest, RejectsWrongTensorShape)
{
  semantic_vision::RawTensor tensor = make_detection_tensor();
  tensor.shape = {1U, 38U, 300U};

  semantic_vision::Yolo26Decoder decoder;
  std::vector<semantic_vision::DetectionCandidate> candidates(1);
  const semantic_vision::Status status = decoder.decode(tensor, 0.25F, 80, candidates);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_TRUE(candidates.empty());
}

TEST(Yolo26DecoderTest, RejectsNonFiniteAcceptedCandidate)
{
  semantic_vision::RawTensor tensor = make_detection_tensor();
  tensor.data[2] = std::numeric_limits<float>::quiet_NaN();
  tensor.data[4] = 0.8F;

  semantic_vision::Yolo26Decoder decoder;
  std::vector<semantic_vision::DetectionCandidate> candidates;
  const semantic_vision::Status status = decoder.decode(tensor, 0.25F, 80, candidates);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInternalError);
  EXPECT_TRUE(candidates.empty());
}

TEST(Yolo26DecoderTest, QualityModeSkipsMalformedAcceptedCandidate)
{
  semantic_vision::RawTensor tensor = make_detection_tensor();
  tensor.data[0] = 20.0F;
  tensor.data[2] = 10.0F;
  tensor.data[4] = 0.001F;

  semantic_vision::Yolo26Decoder decoder;
  std::vector<semantic_vision::DetectionCandidate> candidates;
  const semantic_vision::Status status = decoder.decode(tensor, 0.001F, 80, candidates, true);

  EXPECT_TRUE(status.is_ok()) << status.message();
  EXPECT_TRUE(candidates.empty());
}
