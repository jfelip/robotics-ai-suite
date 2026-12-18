// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/status.h"

namespace semantic_vision
{

Status::Status() : code_(StatusCode::kOk) {}

Status::Status(StatusCode code, const std::string & message) : code_(code), message_(message) {}

Status Status::ok() { return Status(); }

Status Status::error(StatusCode code, const std::string & message) { return Status(code, message); }

bool Status::is_ok() const { return code_ == StatusCode::kOk; }

StatusCode Status::code() const { return code_; }

const std::string & Status::message() const { return message_; }

}  // namespace semantic_vision
