// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__BATCH_TENSOR_SPLITTER_H_
#define SEMANTIC_VISION_CORE__BATCH_TENSOR_SPLITTER_H_

#include <cstddef>
#include <vector>

#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

class BatchTensorSplitter final
{
public:
  Status slice(
    const RawTensor & input, std::size_t batch, std::size_t batch_index, RawTensor & output) const;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__BATCH_TENSOR_SPLITTER_H_
