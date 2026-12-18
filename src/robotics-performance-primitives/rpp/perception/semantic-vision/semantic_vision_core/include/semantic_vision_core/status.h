// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__STATUS_H_
#define SEMANTIC_VISION_CORE__STATUS_H_

#include <string>

namespace semantic_vision
{

enum class StatusCode
{
  kOk = 0,
  kInvalidArgument,
  kNotFound,
  kOpenVinoError,
  kInternalError
};

class Status final
{
public:
  Status();

  static Status ok();
  static Status error(StatusCode code, const std::string & message);

  bool is_ok() const;
  StatusCode code() const;
  const std::string & message() const;

private:
  Status(StatusCode code, const std::string & message);

  StatusCode code_;
  std::string message_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__STATUS_H_
