// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_ROS__VISION_INSTANCE_CONVERTER_H_
#define SEMANTIC_VISION_ROS__VISION_INSTANCE_CONVERTER_H_

#include <semantic_vision_msgs/msg/vision_instance_array.hpp>
#include <std_msgs/msg/header.hpp>
#include <string>

#include "semantic_vision_core/class_manifest.h"
#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/status.h"
#include "semantic_vision_core/temporal_types.h"

namespace semantic_vision
{

struct VisionInstanceConverterConfig
{
  std::string stream_id;
  std::string model_name;
  std::string precision;
  std::string device;
  std::string source_profile;
  int input_size = 640;
  int source_subsampling_factor = 1;
  std::uint64_t profile_generation = 1U;
  bool downsampled = false;
  bool enable_masks = true;

  Status validate() const;
};

class VisionInstanceConverter final
{
public:
  Status convert(
    const std_msgs::msg::Header & header, const InferenceResult & inference,
    const TemporalFusionResult & temporal, const ClassManifest & class_manifest,
    const VisionInstanceConverterConfig & config,
    semantic_vision_msgs::msg::VisionInstanceArray & output) const;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_ROS__VISION_INSTANCE_CONVERTER_H_
