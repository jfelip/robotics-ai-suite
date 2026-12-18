// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <vector>

#include "semantic_vision_core/batch_tensor_splitter.h"

TEST(BatchTensorSplitterTest, SplitsEachBatchWithoutMixingImages)
{
  semantic_vision::RawTensor tensor;
  tensor.name = "output";
  tensor.shape = {4U, 2U, 3U};
  tensor.data.resize(24U);
  for (std::size_t index = 0U; index < tensor.data.size(); ++index) {
    tensor.data[index] = static_cast<float>(index);
  }

  const semantic_vision::BatchTensorSplitter splitter;
  for (std::size_t index = 0U; index < 4U; ++index) {
    semantic_vision::RawTensor slice;
    const semantic_vision::Status status = splitter.slice(tensor, 4U, index, slice);

    ASSERT_TRUE(status.is_ok()) << status.message();
    EXPECT_EQ(slice.name, "output");
    EXPECT_EQ(slice.shape, std::vector<std::size_t>({1U, 2U, 3U}));
    ASSERT_EQ(slice.data.size(), 6U);
    EXPECT_FLOAT_EQ(slice.data.front(), static_cast<float>(index * 6U));
    EXPECT_FLOAT_EQ(slice.data.back(), static_cast<float>(index * 6U + 5U));
  }
}

TEST(BatchTensorSplitterTest, RejectsShapeAndElementCountMismatch)
{
  semantic_vision::RawTensor tensor;
  tensor.shape = {2U, 3U};
  tensor.data.assign(6U, 0.0F);
  const semantic_vision::BatchTensorSplitter splitter;
  semantic_vision::RawTensor slice;

  semantic_vision::Status status = splitter.slice(tensor, 3U, 0U, slice);
  EXPECT_FALSE(status.is_ok());
  EXPECT_TRUE(slice.data.empty());

  tensor.shape = {2U, 4U};
  status = splitter.slice(tensor, 2U, 0U, slice);
  EXPECT_FALSE(status.is_ok());
  EXPECT_TRUE(slice.data.empty());
}
