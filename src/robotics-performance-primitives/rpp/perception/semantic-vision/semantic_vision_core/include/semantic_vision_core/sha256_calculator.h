// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__SHA256_CALCULATOR_H_
#define SEMANTIC_VISION_CORE__SHA256_CALCULATOR_H_

#include <string>

#include "semantic_vision_core/status.h"

namespace semantic_vision
{

class Sha256Calculator
{
public:
  Status file(const std::string & path, std::string & output) const;
  Status text(const std::string & value, std::string & output) const;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__SHA256_CALCULATOR_H_
