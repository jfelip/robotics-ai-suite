// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/model_identity.h"

namespace semantic_vision
{

std::string model_size_name(ModelSize size)
{
  switch (size) {
    case ModelSize::kNano:
      return "n";
    case ModelSize::kSmall:
      return "s";
    case ModelSize::kMedium:
      return "m";
    case ModelSize::kLarge:
      return "l";
    case ModelSize::kExtraLarge:
      return "x";
  }
  return "";
}

std::string model_precision_name(ModelPrecision precision)
{
  switch (precision) {
    case ModelPrecision::kFp32:
      return "fp32";
    case ModelPrecision::kFp16:
      return "fp16";
    case ModelPrecision::kInt8:
      return "int8";
  }
  return "";
}

}  // namespace semantic_vision
