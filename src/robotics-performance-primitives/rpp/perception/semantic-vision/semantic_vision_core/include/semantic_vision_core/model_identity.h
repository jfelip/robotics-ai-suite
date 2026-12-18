// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MODEL_IDENTITY_H_
#define SEMANTIC_VISION_CORE__MODEL_IDENTITY_H_

#include <string>

#include "semantic_vision_core/model_types.h"

namespace semantic_vision
{

enum class ModelSize
{
  kNano = 0,
  kSmall,
  kMedium,
  kLarge,
  kExtraLarge
};

enum class ModelPrecision
{
  kFp32 = 0,
  kFp16,
  kInt8
};

std::string model_size_name(ModelSize size);
std::string model_precision_name(ModelPrecision precision);

struct ModelIdentity
{
  ModelSize size = ModelSize::kNano;
  ModelPrecision precision = ModelPrecision::kFp16;
  int batch = 1;
  int input_width = 640;
  int input_height = 640;
  std::string key;
  std::string directory;
  std::string file;
};

struct ModelArtifact
{
  ModelIdentity identity;
  ModelPaths paths;
  std::string metadata;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MODEL_IDENTITY_H_
