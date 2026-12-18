// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_ros/vision_instance_converter.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <limits>
#include <new>
#include <sensor_msgs/msg/image.hpp>
#include <string>
#include <utility>

namespace semantic_vision
{
namespace
{

bool valid_box(const SourceBox & box, int width, int height)
{
  return std::isfinite(box.x1) && std::isfinite(box.y1) && std::isfinite(box.x2) &&
         std::isfinite(box.y2) && box.x1 >= 0.0F && box.y1 >= 0.0F && box.x2 > box.x1 &&
         box.y2 > box.y1 && box.x2 <= static_cast<float>(width) &&
         box.y2 <= static_cast<float>(height);
}

bool valid_timing(double value)
{
  return std::isfinite(value) && value >= 0.0 &&
         value <= static_cast<double>(std::numeric_limits<float>::max());
}

Status make_mask(
  const std_msgs::msg::Header & header, const cv::Mat & source, sensor_msgs::msg::Image & output)
{
  if (source.empty() || source.type() != CV_8UC1) {
    return Status::error(StatusCode::kInvalidArgument, "instance compact mask is invalid");
  }
  sensor_msgs::msg::Image mask;
  mask.header = header;
  mask.height = static_cast<std::uint32_t>(source.rows);
  mask.width = static_cast<std::uint32_t>(source.cols);
  mask.encoding = "mono8";
  mask.is_bigendian = 0;
  mask.step = static_cast<std::uint32_t>(source.cols);
  mask.data.assign(
    static_cast<std::size_t>(source.cols) * static_cast<std::size_t>(source.rows), 0U);
  for (int row = 0; row < source.rows; ++row) {
    const std::uint8_t * source_row = source.ptr<std::uint8_t>(row);
    std::uint8_t * destination =
      mask.data.data() + static_cast<std::size_t>(row) * static_cast<std::size_t>(source.cols);
    std::memcpy(destination, source_row, static_cast<std::size_t>(source.cols));
  }
  output = mask;
  return Status::ok();
}

}  // namespace

Status VisionInstanceConverterConfig::validate() const
{
  if (
    stream_id.empty() || model_name.empty() || precision.empty() || device.empty() ||
    source_profile.empty() ||
    (source_subsampling_factor != 1 && source_subsampling_factor != 2 &&
     source_subsampling_factor != 4) ||
    input_size <= 0) {
    return Status::error(
      StatusCode::kInvalidArgument, "vision instance converter configuration is incomplete");
  }
  return Status::ok();
}

Status VisionInstanceConverter::convert(
  const std_msgs::msg::Header & header, const InferenceResult & inference,
  const TemporalFusionResult & temporal, const ClassManifest & class_manifest,
  const VisionInstanceConverterConfig & config,
  semantic_vision_msgs::msg::VisionInstanceArray & output) const
{
  Status status = config.validate();
  if (!status.is_ok()) {
    return status;
  }
  const int width = inference.letterbox.source_width;
  const int height = inference.letterbox.source_height;
  const double postprocess_ms = inference.timings.decode_ms + inference.timings.coordinate_ms +
                                inference.timings.mask_ms + inference.timings.roi_ms;
  const double total_pipeline_ms =
    inference.timings.preprocess_ms + inference.timings.inference_ms + postprocess_ms;
  if (
    width <= 0 || height <= 0 || !valid_timing(inference.timings.preprocess_ms) ||
    !valid_timing(inference.timings.inference_ms) || !valid_timing(inference.timings.decode_ms) ||
    !valid_timing(inference.timings.coordinate_ms) || !valid_timing(inference.timings.mask_ms) ||
    !valid_timing(inference.timings.roi_ms) || !valid_timing(postprocess_ms) ||
    !valid_timing(total_pipeline_ms) ||
    temporal.instances.size() >
      static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max())) {
    return Status::error(
      StatusCode::kInvalidArgument, "vision instance conversion input is invalid");
  }

  try {
    semantic_vision_msgs::msg::VisionInstanceArray message;
    message.header = header;
    message.stream_id = config.stream_id;
    message.frame_id = header.frame_id;
    message.model_name = config.model_name;
    message.precision = config.precision;
    message.device = config.device;
    message.imgsz = static_cast<std::uint32_t>(config.input_size);
    message.source_width = static_cast<std::uint32_t>(width);
    message.source_height = static_cast<std::uint32_t>(height);
    message.source_profile = config.source_profile;
    message.source_subsampling_factor =
      static_cast<std::uint32_t>(config.source_subsampling_factor);
    message.profile_generation = config.profile_generation;
    message.downsampled = config.downsampled;
    message.class_manifest_id = class_manifest.manifest_id();
    message.class_manifest_sha256 = class_manifest.fingerprint();
    message.preprocess_ms = static_cast<float>(inference.timings.preprocess_ms);
    message.infer_ms = static_cast<float>(inference.timings.inference_ms);
    message.postprocess_ms = static_cast<float>(postprocess_ms);
    message.total_pipeline_ms = static_cast<float>(total_pipeline_ms);
    message.active_tracks = static_cast<std::uint32_t>(temporal.instances.size());
    message.global_change_score = std::numeric_limits<float>::quiet_NaN();
    message.instances.reserve(temporal.instances.size());

    for (const TemporalInstance & temporal_instance : temporal.instances) {
      const ClassDefinition * observed_definition =
        class_manifest.find(temporal_instance.observed_class_id);
      const ClassDefinition * stabilized_definition =
        class_manifest.find(temporal_instance.stabilized_class_id);
      if (
        !temporal_instance.observed || temporal_instance.track_id < 0 ||
        temporal_instance.age <= 0 || temporal_instance.missed_frames != 0 ||
        temporal_instance.observed_class_id < 0 ||
        !std::isfinite(temporal_instance.observed_class_confidence) ||
        temporal_instance.observed_class_confidence < 0.0F ||
        temporal_instance.observed_class_confidence > 1.0F ||
        temporal_instance.stabilized_class_id < 0 ||
        !std::isfinite(temporal_instance.stabilized_class_confidence) ||
        temporal_instance.stabilized_class_confidence < 0.0F ||
        temporal_instance.stabilized_class_confidence > 1.0F || observed_definition == nullptr ||
        stabilized_definition == nullptr || !observed_definition->enabled ||
        !stabilized_definition->enabled ||
        !valid_box(temporal_instance.instance.source_box, width, height)) {
        return Status::error(
          StatusCode::kInvalidArgument, "temporal output violates the observed-instance contract");
      }

      semantic_vision_msgs::msg::VisionInstance instance;
      instance.header = header;
      instance.track_id = static_cast<std::uint32_t>(temporal_instance.track_id);
      instance.class_id = temporal_instance.stabilized_class_id;
      instance.class_name = stabilized_definition->name;
      instance.confidence = temporal_instance.stabilized_class_confidence;
      instance.observed_class_id = temporal_instance.observed_class_id;
      instance.observed_class_name = observed_definition->name;
      instance.observed_confidence = temporal_instance.observed_class_confidence;
      instance.bbox_xyxy = {
        temporal_instance.instance.source_box.x1, temporal_instance.instance.source_box.y1,
        temporal_instance.instance.source_box.x2, temporal_instance.instance.source_box.y2};
      if (config.enable_masks && !temporal_instance.instance.roi_mask.empty()) {
        const InstanceResult & source_instance = temporal_instance.instance;
        if (
          source_instance.roi_x < 0 || source_instance.roi_y < 0 ||
          source_instance.roi_mask.cols <= 0 || source_instance.roi_mask.rows <= 0 ||
          source_instance.roi_x > width - source_instance.roi_mask.cols ||
          source_instance.roi_y > height - source_instance.roi_mask.rows ||
          source_instance.pre_erosion_roi_mask.size() != source_instance.roi_mask.size()) {
          return Status::error(
            StatusCode::kInvalidArgument, "instance ROI mask is invalid for the source image");
        }
        instance.roi_x = source_instance.roi_x;
        instance.roi_y = source_instance.roi_y;
        instance.roi_width = static_cast<std::uint32_t>(source_instance.roi_mask.cols);
        instance.roi_height = static_cast<std::uint32_t>(source_instance.roi_mask.rows);
        status = make_mask(header, source_instance.pre_erosion_roi_mask, instance.pre_erosion_mask);
        if (!status.is_ok()) {
          return status;
        }
        status = make_mask(header, source_instance.roi_mask, instance.eroded_mask);
        if (!status.is_ok()) {
          return status;
        }
        instance.has_mask = true;
      } else {
        instance.pre_erosion_mask.header = header;
        instance.eroded_mask.header = header;
        instance.has_mask = false;
      }
      instance.uncertainty = std::numeric_limits<float>::quiet_NaN();
      instance.stable = temporal.stabilized && temporal_instance.age > 1;
      instance.age_frames = static_cast<std::uint32_t>(temporal_instance.age);
      instance.miss_count = 0U;
      instance.conf_ema = temporal_instance.stabilized_class_confidence;
      instance.change_score = std::numeric_limits<float>::quiet_NaN();
      instance.depth_median_m = std::numeric_limits<float>::quiet_NaN();
      instance.depth_valid_frac = std::numeric_limits<float>::quiet_NaN();
      message.instances.push_back(instance);
    }

    output = std::move(message);
    return Status::ok();
  } catch (const std::bad_alloc &) {
    return Status::error(
      StatusCode::kInternalError, "cannot allocate the observed-instance ROS message");
  } catch (const std::exception & exception) {
    return Status::error(
      StatusCode::kInternalError,
      "cannot construct the observed-instance ROS message: " + std::string(exception.what()));
  }
}

}  // namespace semantic_vision
