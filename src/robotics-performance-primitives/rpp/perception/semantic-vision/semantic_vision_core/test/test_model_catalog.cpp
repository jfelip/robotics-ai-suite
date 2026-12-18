// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <set>
#include <string>
#include <vector>

#include "semantic_vision_core/model_catalog.h"

TEST(ModelCatalogTest, BuildsCanonicalIdentity)
{
  const semantic_vision::ModelCatalog catalog("/unused");
  semantic_vision::ModelIdentity identity;

  const semantic_vision::Status status = catalog.identify("x", "int8", identity);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(identity.key, "yolo26x-seg-int8-b1-640x640");
  EXPECT_EQ(identity.directory, "yolo26x-seg-int8");
  EXPECT_EQ(identity.file, "yolo26x-seg");
  EXPECT_EQ(identity.batch, 1);
  EXPECT_EQ(identity.input_width, 640);
  EXPECT_EQ(identity.input_height, 640);
}

TEST(ModelCatalogTest, ListsFifteenUniqueBaselineModels)
{
  const semantic_vision::ModelCatalog catalog("/unused");
  const std::vector<semantic_vision::ModelIdentity> models = catalog.expected_models();
  std::set<std::string> keys;
  for (const semantic_vision::ModelIdentity & identity : models) {
    keys.insert(identity.key);
  }

  EXPECT_EQ(models.size(), 15U);
  EXPECT_EQ(keys.size(), 15U);
}

TEST(ModelCatalogTest, BuildsExpandedIdentity)
{
  const semantic_vision::ModelCatalog catalog("/unused");
  semantic_vision::ModelIdentity identity;

  const semantic_vision::Status status = catalog.identify("s", "fp16", 4, 1280, 1280, identity);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(identity.key, "yolo26s-seg-fp16-b4-1280x1280");
  EXPECT_EQ(identity.directory, identity.key);
  EXPECT_EQ(identity.file, "yolo26s-seg");
  EXPECT_EQ(identity.batch, 4);
  EXPECT_EQ(identity.input_width, 1280);
  EXPECT_EQ(identity.input_height, 1280);
}

TEST(ModelCatalogTest, ListsOneHundredEightyUniquePlannedModels)
{
  const semantic_vision::ModelCatalog catalog("/unused");
  const std::vector<semantic_vision::ModelIdentity> models = catalog.planned_models();
  std::set<std::string> keys;
  for (const semantic_vision::ModelIdentity & identity : models) {
    keys.insert(identity.key);
  }

  EXPECT_EQ(models.size(), 180U);
  EXPECT_EQ(keys.size(), 180U);
}

TEST(ModelCatalogTest, RejectsUnsupportedIdentityTokens)
{
  const semantic_vision::ModelCatalog catalog("/unused");
  semantic_vision::ModelIdentity identity;

  semantic_vision::Status status = catalog.identify("xl", "fp16", identity);
  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);

  status = catalog.identify("n", "bf16", identity);
  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);

  status = catalog.identify("n", "fp16", 0, 640, 640, identity);
  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);

  status = catalog.identify("n", "fp16", 2, 120, 120, identity);
  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);

  status = catalog.identify("n", "fp16", 2, 640, 320, identity);
  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
}

TEST(ModelCatalogTest, BuildsPipelineConfigFromIdentity)
{
  const semantic_vision::ModelCatalog catalog("/models");
  semantic_vision::ModelIdentity identity;
  ASSERT_TRUE(catalog.identify("m", "int8", identity).is_ok());

  semantic_vision::PipelineConfig config;
  const semantic_vision::Status status =
    catalog.make_pipeline_config(identity, "NPU", semantic_vision::OutputMode::kInstances, config);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(config.models_dir, "/models");
  EXPECT_EQ(config.model_directory, "yolo26m-seg-int8");
  EXPECT_EQ(config.model_file, "yolo26m-seg");
  EXPECT_EQ(config.model_precision, "int8");
  EXPECT_EQ(config.device, "NPU");
  EXPECT_EQ(config.batch, 1);
  EXPECT_EQ(config.input_width, 640);
  EXPECT_EQ(config.input_height, 640);
  EXPECT_EQ(config.output_mode, semantic_vision::OutputMode::kInstances);
}

TEST(ModelCatalogTest, RejectsEmptyPipelineDevice)
{
  const semantic_vision::ModelCatalog catalog("/models");
  semantic_vision::ModelIdentity identity;
  ASSERT_TRUE(catalog.identify("n", "fp16", identity).is_ok());

  semantic_vision::PipelineConfig config;
  const semantic_vision::Status status =
    catalog.make_pipeline_config(identity, "", semantic_vision::OutputMode::kRaw, config);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
}

TEST(ModelCatalogTest, BuildsExpandedPipelineConfig)
{
  const semantic_vision::ModelCatalog catalog("/models");
  semantic_vision::ModelIdentity identity;
  ASSERT_TRUE(catalog.identify("n", "fp16", 2, 320, 320, identity).is_ok());

  semantic_vision::PipelineConfig config;
  const semantic_vision::Status status =
    catalog.make_pipeline_config(identity, "CPU", semantic_vision::OutputMode::kRaw, config);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(config.model_directory, "yolo26n-seg-fp16-b2-320x320");
  EXPECT_EQ(config.batch, 2);
  EXPECT_EQ(config.input_width, 320);
  EXPECT_EQ(config.input_height, 320);
}

TEST(ModelCatalogTest, ResolvesExpandedIdentityAsMissingArtifact)
{
  const semantic_vision::ModelCatalog catalog("/models");
  semantic_vision::ModelIdentity identity;
  ASSERT_TRUE(catalog.identify("n", "fp16", 2, 320, 320, identity).is_ok());

  semantic_vision::ModelArtifact artifact;
  const semantic_vision::Status status = catalog.resolve(identity, artifact);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kNotFound);
  EXPECT_NE(status.message().find(identity.directory), std::string::npos);
}
