// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/model_store.h"

#include "path_utils.h"

namespace semantic_vision
{

ModelStore::ModelStore(const std::string & root) : root_(root) {}

const std::string & ModelStore::root() const { return root_; }

Status ModelStore::resolve(
  const std::string & model_directory, const std::string & model_file, ModelPaths & output) const
{
  output = ModelPaths();

  if (root_.empty()) {
    return Status::error(StatusCode::kInvalidArgument, "models_dir is empty");
  }
  if (model_directory.empty() || model_file.empty()) {
    return Status::error(
      StatusCode::kInvalidArgument, "model directory and file name must not be empty");
  }

  const std::string directory = detail::join_path(root_, model_directory);
  output.xml = detail::join_path(directory, model_file + ".xml");
  output.bin = detail::join_path(directory, model_file + ".bin");

  if (!detail::is_readable_file(output.xml)) {
    const std::string message = "model XML is not readable: " + output.xml;
    output = ModelPaths();
    return Status::error(StatusCode::kNotFound, message);
  }
  if (!detail::is_readable_file(output.bin)) {
    const std::string message = "model BIN is not readable: " + output.bin;
    output = ModelPaths();
    return Status::error(StatusCode::kNotFound, message);
  }

  return Status::ok();
}

}  // namespace semantic_vision
