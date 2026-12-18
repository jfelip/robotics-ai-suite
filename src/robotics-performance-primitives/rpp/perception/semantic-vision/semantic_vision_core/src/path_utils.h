// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__PATH_UTILS_H_
#define SEMANTIC_VISION_CORE__PATH_UTILS_H_

#include <fstream>
#include <string>

namespace semantic_vision
{
namespace detail
{

inline std::string join_path(const std::string & left, const std::string & right)
{
  if (left.empty() || left.back() == '/') {
    return left + right;
  }
  return left + "/" + right;
}

inline bool is_readable_file(const std::string & path)
{
  std::ifstream stream(path, std::ios::binary);
  return stream.good();
}

}  // namespace detail
}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__PATH_UTILS_H_
