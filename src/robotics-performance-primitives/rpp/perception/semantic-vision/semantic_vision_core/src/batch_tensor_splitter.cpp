// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/batch_tensor_splitter.h"

#include <limits>

namespace semantic_vision
{

Status BatchTensorSplitter::slice(
  const RawTensor & input, std::size_t batch, std::size_t batch_index, RawTensor & output) const
{
  output = RawTensor();
  if (batch == 0U || batch > 4U || batch_index >= batch) {
    return Status::error(StatusCode::kInvalidArgument, "tensor batch or batch index is invalid");
  }
  if (input.shape.empty() || input.shape[0] != batch) {
    return Status::error(
      StatusCode::kInvalidArgument, "tensor first dimension does not match the requested batch");
  }

  std::size_t slice_size = 1U;
  for (std::size_t index = 1U; index < input.shape.size(); ++index) {
    const std::size_t dimension = input.shape[index];
    if (dimension == 0U || slice_size > std::numeric_limits<std::size_t>::max() / dimension) {
      return Status::error(
        StatusCode::kInvalidArgument, "tensor shape contains an invalid dimension");
    }
    slice_size *= dimension;
  }
  if (
    slice_size > std::numeric_limits<std::size_t>::max() / batch ||
    input.data.size() != slice_size * batch) {
    return Status::error(
      StatusCode::kInvalidArgument, "tensor element count does not match its shape");
  }

  output.name = input.name;
  output.shape = input.shape;
  output.shape[0] = 1U;
  const std::size_t begin = batch_index * slice_size;
  output.data.assign(
    input.data.begin() + static_cast<std::ptrdiff_t>(begin),
    input.data.begin() + static_cast<std::ptrdiff_t>(begin + slice_size));
  return Status::ok();
}

}  // namespace semantic_vision
