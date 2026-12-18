// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/model_catalog.h"

#include "path_utils.h"
#include "semantic_vision_core/model_store.h"

namespace semantic_vision
{
namespace
{

bool parse_size(const std::string & text, ModelSize & output)
{
  if (text == "n" || text == "nano") {
    output = ModelSize::kNano;
  } else if (text == "s" || text == "small") {
    output = ModelSize::kSmall;
  } else if (text == "m" || text == "medium") {
    output = ModelSize::kMedium;
  } else if (text == "l" || text == "large") {
    output = ModelSize::kLarge;
  } else if (text == "x" || text == "xlarge") {
    output = ModelSize::kExtraLarge;
  } else {
    return false;
  }
  return true;
}

bool parse_precision(const std::string & text, ModelPrecision & output)
{
  if (text == "fp32") {
    output = ModelPrecision::kFp32;
  } else if (text == "fp16") {
    output = ModelPrecision::kFp16;
  } else if (text == "int8") {
    output = ModelPrecision::kInt8;
  } else {
    return false;
  }
  return true;
}

Status build_identity(
  ModelSize size, ModelPrecision precision, int batch, int input_width, int input_height,
  ModelIdentity & output)
{
  output = ModelIdentity();
  const std::string size_text = model_size_name(size);
  const std::string precision_text = model_precision_name(precision);
  if (size_text.empty() || precision_text.empty()) {
    return Status::error(StatusCode::kInvalidArgument, "model size or precision enum is invalid");
  }
  if (batch < 1 || batch > 4) {
    return Status::error(StatusCode::kInvalidArgument, "model batch must be in the range 1 to 4");
  }
  if (
    input_width != input_height ||
    (input_width != 320 && input_width != 640 && input_width != 1280)) {
    return Status::error(
      StatusCode::kInvalidArgument, "model input must be square with size 320, 640, or 1280");
  }

  output.size = size;
  output.precision = precision;
  output.batch = batch;
  output.input_width = input_width;
  output.input_height = input_height;
  output.file = "yolo26" + size_text + "-seg";
  const std::string base = output.file + "-" + precision_text;
  output.key = base + "-b" + std::to_string(batch) + "-" + std::to_string(input_width) + "x" +
               std::to_string(input_height);
  output.directory = batch == 1 && input_width == 640 ? base : output.key;
  return Status::ok();
}

}  // namespace

ModelCatalog::ModelCatalog(const std::string & models_dir) : models_dir_(models_dir) {}

Status ModelCatalog::identify(
  const std::string & size, const std::string & precision, ModelIdentity & output) const
{
  output = ModelIdentity();
  ModelSize parsed_size = ModelSize::kNano;
  ModelPrecision parsed_precision = ModelPrecision::kFp16;
  if (!parse_size(size, parsed_size)) {
    return Status::error(
      StatusCode::kInvalidArgument, "model size must be n/s/m/l/x or its full name");
  }
  if (!parse_precision(precision, parsed_precision)) {
    return Status::error(
      StatusCode::kInvalidArgument, "model precision must be one of: fp32, fp16, int8");
  }
  return build_identity(parsed_size, parsed_precision, 1, 640, 640, output);
}

Status ModelCatalog::identify(
  const std::string & size, const std::string & precision, int batch, int input_width,
  int input_height, ModelIdentity & output) const
{
  output = ModelIdentity();
  ModelSize parsed_size = ModelSize::kNano;
  ModelPrecision parsed_precision = ModelPrecision::kFp16;
  if (!parse_size(size, parsed_size)) {
    return Status::error(
      StatusCode::kInvalidArgument, "model size must be n/s/m/l/x or its full name");
  }
  if (!parse_precision(precision, parsed_precision)) {
    return Status::error(
      StatusCode::kInvalidArgument, "model precision must be one of: fp32, fp16, int8");
  }
  return build_identity(parsed_size, parsed_precision, batch, input_width, input_height, output);
}

std::vector<ModelIdentity> ModelCatalog::expected_models() const
{
  const ModelSize sizes[] = {
    ModelSize::kNano, ModelSize::kSmall, ModelSize::kMedium, ModelSize::kLarge,
    ModelSize::kExtraLarge};
  const ModelPrecision precisions[] = {
    ModelPrecision::kFp32, ModelPrecision::kFp16, ModelPrecision::kInt8};

  std::vector<ModelIdentity> output;
  output.reserve(15U);
  for (ModelSize size : sizes) {
    for (ModelPrecision precision : precisions) {
      ModelIdentity identity;
      if (build_identity(size, precision, 1, 640, 640, identity).is_ok()) {
        output.push_back(identity);
      }
    }
  }
  return output;
}

std::vector<ModelIdentity> ModelCatalog::planned_models() const
{
  const ModelSize sizes[] = {
    ModelSize::kNano, ModelSize::kSmall, ModelSize::kMedium, ModelSize::kLarge,
    ModelSize::kExtraLarge};
  const ModelPrecision precisions[] = {
    ModelPrecision::kFp32, ModelPrecision::kFp16, ModelPrecision::kInt8};
  const int batches[] = {1, 2, 3, 4};
  const int input_sizes[] = {320, 640, 1280};

  std::vector<ModelIdentity> output;
  output.reserve(180U);
  for (ModelSize size : sizes) {
    for (ModelPrecision precision : precisions) {
      for (int batch : batches) {
        for (int input_size : input_sizes) {
          ModelIdentity identity;
          if (build_identity(size, precision, batch, input_size, input_size, identity).is_ok()) {
            output.push_back(identity);
          }
        }
      }
    }
  }
  return output;
}

Status ModelCatalog::resolve(const ModelIdentity & identity, ModelArtifact & output) const
{
  output = ModelArtifact();
  ModelIdentity canonical;
  Status status = build_identity(
    identity.size, identity.precision, identity.batch, identity.input_width, identity.input_height,
    canonical);
  if (!status.is_ok()) {
    return status;
  }

  ModelStore store(models_dir_);
  ModelPaths paths;
  status = store.resolve(canonical.directory, canonical.file, paths);
  if (!status.is_ok()) {
    return status;
  }

  const std::string metadata =
    detail::join_path(detail::join_path(models_dir_, canonical.directory), "metadata.yaml");
  if (!detail::is_readable_file(metadata)) {
    return Status::error(StatusCode::kNotFound, "model metadata is not readable: " + metadata);
  }

  output.identity = canonical;
  output.paths = paths;
  output.metadata = metadata;
  return Status::ok();
}

Status ModelCatalog::make_pipeline_config(
  const ModelIdentity & identity, const std::string & device, OutputMode output_mode,
  PipelineConfig & output) const
{
  output = PipelineConfig();
  if (device.empty()) {
    return Status::error(StatusCode::kInvalidArgument, "pipeline device is empty");
  }

  ModelIdentity canonical;
  Status status = build_identity(
    identity.size, identity.precision, identity.batch, identity.input_width, identity.input_height,
    canonical);
  if (!status.is_ok()) {
    return status;
  }
  const std::string precision = model_precision_name(canonical.precision);
  if (precision.empty()) {
    return Status::error(StatusCode::kInvalidArgument, "model precision enum is invalid");
  }

  output.models_dir = models_dir_;
  output.model_directory = canonical.directory;
  output.model_file = canonical.file;
  output.model_precision = precision;
  output.device = device;
  output.batch = canonical.batch;
  output.input_width = canonical.input_width;
  output.input_height = canonical.input_height;
  output.output_mode = output_mode;
  return Status::ok();
}

}  // namespace semantic_vision
