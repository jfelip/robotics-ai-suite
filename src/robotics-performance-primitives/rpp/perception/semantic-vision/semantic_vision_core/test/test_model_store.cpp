// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "semantic_vision_core/model_store.h"

TEST(ModelStoreTest, RejectsEmptyRoot)
{
  const semantic_vision::ModelStore store("");
  semantic_vision::ModelPaths paths;

  const semantic_vision::Status status = store.resolve("model", "network", paths);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_TRUE(paths.xml.empty());
  EXPECT_TRUE(paths.bin.empty());
}

TEST(ModelStoreTest, ReportsMissingArtifacts)
{
  const semantic_vision::ModelStore store("/path/that/does/not/exist");
  semantic_vision::ModelPaths paths;

  const semantic_vision::Status status = store.resolve("model", "network", paths);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kNotFound);
  EXPECT_TRUE(paths.xml.empty());
  EXPECT_TRUE(paths.bin.empty());
}
