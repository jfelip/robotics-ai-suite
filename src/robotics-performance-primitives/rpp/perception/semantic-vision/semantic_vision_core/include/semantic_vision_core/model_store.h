// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MODEL_STORE_H_
#define SEMANTIC_VISION_CORE__MODEL_STORE_H_

#include <string>

#include "semantic_vision_core/model_types.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

class ModelStore final
{
public:
  explicit ModelStore(const std::string & root);

  const std::string & root() const;

  Status resolve(
    const std::string & model_directory, const std::string & model_file, ModelPaths & output) const;

private:
  std::string root_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MODEL_STORE_H_
