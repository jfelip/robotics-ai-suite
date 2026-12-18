// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "semantic_vision_core/mask_decoder.h"

namespace
{

semantic_vision::RawTensor make_prototypes()
{
  semantic_vision::RawTensor prototypes;
  prototypes.name = "prototypes";
  prototypes.shape = {1U, 32U, 2U, 2U};
  prototypes.data.assign(32U * 2U * 2U, 0.0F);
  prototypes.data[0] = 0.0F;
  prototypes.data[1] = 1.0F;
  prototypes.data[2] = -1.0F;
  prototypes.data[3] = 2.0F;
  return prototypes;
}

semantic_vision::DetectionCandidate make_candidate()
{
  semantic_vision::DetectionCandidate candidate;
  candidate.x1 = 0.0F;
  candidate.y1 = 0.0F;
  candidate.x2 = 8.0F;
  candidate.y2 = 8.0F;
  candidate.mask_coefficients[0] = 1.0F;
  return candidate;
}

}  // namespace

TEST(MaskDecoderTest, MultipliesPrototypesAndAppliesSigmoid)
{
  const semantic_vision::MaskDecoder decoder(8, 8);
  const semantic_vision::RawTensor prototypes = make_prototypes();
  const semantic_vision::DetectionCandidate candidate = make_candidate();
  semantic_vision::ProbabilityMask mask;

  const semantic_vision::Status status = decoder.decode(candidate, prototypes, mask);

  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_EQ(mask.data.size(), 4U);
  EXPECT_NEAR(mask.data[0], 0.5F, 1.0e-6F);
  EXPECT_NEAR(mask.data[1], 1.0F / (1.0F + std::exp(-1.0F)), 1.0e-6F);
  EXPECT_NEAR(mask.data[2], 1.0F / (1.0F + std::exp(1.0F)), 1.0e-6F);
  EXPECT_NEAR(mask.data[3], 1.0F / (1.0F + std::exp(-2.0F)), 1.0e-6F);
}

TEST(MaskDecoderTest, RetainsFullProbabilityUntilFinalResolutionCrop)
{
  const semantic_vision::MaskDecoder decoder(8, 8);
  const semantic_vision::RawTensor prototypes = make_prototypes();
  semantic_vision::DetectionCandidate candidate = make_candidate();
  candidate.x2 = 4.0F;
  semantic_vision::ProbabilityMask mask;

  const semantic_vision::Status status = decoder.decode(candidate, prototypes, mask);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_GT(mask.data[0], 0.0F);
  EXPECT_GT(mask.data[1], 0.0F);
  EXPECT_GT(mask.data[2], 0.0F);
  EXPECT_GT(mask.data[3], 0.0F);
}

TEST(MaskDecoderTest, RejectsWrongPrototypeShape)
{
  const semantic_vision::MaskDecoder decoder(8, 8);
  semantic_vision::RawTensor prototypes = make_prototypes();
  prototypes.shape = {1U, 32U, 4U, 1U};
  semantic_vision::ProbabilityMask mask;

  const semantic_vision::Status status = decoder.decode(make_candidate(), prototypes, mask);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_TRUE(mask.data.empty());
}
