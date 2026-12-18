// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "semantic_vision_core/status.h"

TEST(StatusTest, DefaultStatusIsOk)
{
  const semantic_vision::Status status;

  EXPECT_TRUE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kOk);
  EXPECT_TRUE(status.message().empty());
}

TEST(StatusTest, ErrorPreservesCodeAndMessage)
{
  const semantic_vision::Status status =
    semantic_vision::Status::error(semantic_vision::StatusCode::kInvalidArgument, "bad input");

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_EQ(status.message(), "bad input");
}
