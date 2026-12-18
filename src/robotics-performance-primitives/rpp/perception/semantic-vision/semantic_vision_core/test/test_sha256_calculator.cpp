// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "semantic_vision_core/sha256_calculator.h"

TEST(Sha256CalculatorTest, ProducesKnownTextDigest)
{
  const semantic_vision::Sha256Calculator calculator;
  std::string digest;

  const semantic_vision::Status status = calculator.text("abc", digest);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(
    digest,
    "ba7816bf8f01cfea414140de5dae2223"
    "b00361a396177a9cb410ff61f20015ad");
}
