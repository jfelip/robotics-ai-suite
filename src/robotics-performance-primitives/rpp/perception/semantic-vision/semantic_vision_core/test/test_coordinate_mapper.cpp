// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "semantic_vision_core/coordinate_mapper.h"

namespace
{

semantic_vision::LetterboxInfo make_letterbox()
{
  semantic_vision::LetterboxInfo letterbox;
  letterbox.source_width = 1280;
  letterbox.source_height = 720;
  letterbox.model_width = 640;
  letterbox.model_height = 640;
  letterbox.resized_width = 640;
  letterbox.resized_height = 360;
  letterbox.pad_left = 0;
  letterbox.pad_top = 140;
  letterbox.scale = 0.5F;
  return letterbox;
}

}  // namespace

TEST(CoordinateMapperTest, ReversesLetterboxScaleAndPadding)
{
  semantic_vision::DetectionCandidate candidate;
  candidate.x1 = 100.0F;
  candidate.y1 = 190.0F;
  candidate.x2 = 300.0F;
  candidate.y2 = 390.0F;
  semantic_vision::SourceBox source;
  const semantic_vision::CoordinateMapper mapper;

  const semantic_vision::Status status =
    mapper.model_box_to_source(candidate, make_letterbox(), source);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_FLOAT_EQ(source.x1, 200.0F);
  EXPECT_FLOAT_EQ(source.y1, 100.0F);
  EXPECT_FLOAT_EQ(source.x2, 600.0F);
  EXPECT_FLOAT_EQ(source.y2, 500.0F);
}

TEST(CoordinateMapperTest, ClipsBoxToSourceBounds)
{
  semantic_vision::DetectionCandidate candidate;
  candidate.x1 = -20.0F;
  candidate.y1 = 100.0F;
  candidate.x2 = 700.0F;
  candidate.y2 = 540.0F;
  semantic_vision::SourceBox source;
  const semantic_vision::CoordinateMapper mapper;

  const semantic_vision::Status status =
    mapper.model_box_to_source(candidate, make_letterbox(), source);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_FLOAT_EQ(source.x1, 0.0F);
  EXPECT_FLOAT_EQ(source.y1, 0.0F);
  EXPECT_FLOAT_EQ(source.x2, 1280.0F);
  EXPECT_FLOAT_EQ(source.y2, 720.0F);
}

TEST(CoordinateMapperTest, ReportsBoxEntirelyInsidePadding)
{
  semantic_vision::DetectionCandidate candidate;
  candidate.x1 = 10.0F;
  candidate.y1 = 10.0F;
  candidate.x2 = 100.0F;
  candidate.y2 = 100.0F;
  semantic_vision::SourceBox source;
  const semantic_vision::CoordinateMapper mapper;

  const semantic_vision::Status status =
    mapper.model_box_to_source(candidate, make_letterbox(), source);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kNotFound);
}

TEST(CoordinateMapperTest, UsesActualRoundedResizeOnEachAxis)
{
  semantic_vision::LetterboxInfo letterbox;
  letterbox.source_width = 333;
  letterbox.source_height = 200;
  letterbox.model_width = 640;
  letterbox.model_height = 640;
  letterbox.resized_width = 640;
  letterbox.resized_height = 384;
  letterbox.pad_left = 0;
  letterbox.pad_top = 128;
  letterbox.scale = 640.0F / 333.0F;

  semantic_vision::DetectionCandidate candidate;
  candidate.x1 = 100.0F * 640.0F / 333.0F;
  candidate.y1 = 50.0F * 384.0F / 200.0F + 128.0F;
  candidate.x2 = 200.0F * 640.0F / 333.0F;
  candidate.y2 = 150.0F * 384.0F / 200.0F + 128.0F;
  semantic_vision::SourceBox source;
  const semantic_vision::CoordinateMapper mapper;

  const semantic_vision::Status status = mapper.model_box_to_source(candidate, letterbox, source);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_NEAR(source.x1, 100.0F, 1.0e-4F);
  EXPECT_NEAR(source.y1, 50.0F, 1.0e-4F);
  EXPECT_NEAR(source.x2, 200.0F, 1.0e-4F);
  EXPECT_NEAR(source.y2, 150.0F, 1.0e-4F);
}

TEST(CoordinateMapperTest, ReversesPadded1280By720AtAllTensorSizes)
{
  const int tensor_sizes[] = {320, 640, 1280};
  const int resized_heights[] = {180, 360, 720};
  const int pad_tops[] = {70, 140, 280};
  const semantic_vision::CoordinateMapper mapper;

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

    const float scale_x = static_cast<float>(letterbox.resized_width) / 1280.0F;
    const float scale_y = static_cast<float>(letterbox.resized_height) / 720.0F;
    semantic_vision::DetectionCandidate candidate;
    candidate.x1 = 101.25F * scale_x;
    candidate.y1 = 51.5F * scale_y + static_cast<float>(letterbox.pad_top);
    candidate.x2 = 999.75F * scale_x;
    candidate.y2 = 650.25F * scale_y + static_cast<float>(letterbox.pad_top);
    semantic_vision::SourceBox source;

    const semantic_vision::Status status = mapper.model_box_to_source(candidate, letterbox, source);

    ASSERT_TRUE(status.is_ok()) << status.message();
    EXPECT_NEAR(source.x1, 101.25F, 1.0e-3F);
    EXPECT_NEAR(source.y1, 51.5F, 1.0e-3F);
    EXPECT_NEAR(source.x2, 999.75F, 1.0e-3F);
    EXPECT_NEAR(source.y2, 650.25F, 1.0e-3F);
  }
}
