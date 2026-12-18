// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>

#include "semantic_vision_ros/vision_instance_converter.h"

namespace
{

semantic_vision::InferenceResult make_inference()
{
  semantic_vision::InferenceResult inference;
  inference.letterbox.source_width = 8;
  inference.letterbox.source_height = 6;
  inference.timings.preprocess_ms = 0.5;
  inference.timings.inference_ms = 1.5;
  inference.timings.decode_ms = 0.2;
  inference.timings.coordinate_ms = 0.1;
  inference.timings.mask_ms = 0.3;
  inference.timings.roi_ms = 0.4;
  return inference;
}

semantic_vision::TemporalFusionResult make_temporal()
{
  semantic_vision::TemporalFusionResult result;
  result.stabilized = true;
  semantic_vision::TemporalInstance instance;
  instance.track_id = 4;
  instance.age = 2;
  instance.observed = true;
  instance.missed_frames = 0;
  instance.observed_class_id = 42;
  instance.observed_class_confidence = 0.65F;
  instance.stabilized_class_id = 41;
  instance.stabilized_class_confidence = 0.75F;
  instance.instance.source_box.x1 = 2.0F;
  instance.instance.source_box.y1 = 1.0F;
  instance.instance.source_box.x2 = 5.0F;
  instance.instance.source_box.y2 = 3.0F;
  instance.instance.roi_x = 2;
  instance.instance.roi_y = 1;
  instance.instance.pre_erosion_roi_mask = cv::Mat(2, 3, CV_8UC1, cv::Scalar(255));
  instance.instance.roi_mask = instance.instance.pre_erosion_roi_mask.clone();
  instance.instance.roi_mask.at<std::uint8_t>(0, 0) = 0U;
  result.instances.push_back(instance);
  semantic_vision::RetainedTrackState retained;
  retained.track_id = 8;
  result.retained_tracks.push_back(retained);
  return result;
}

semantic_vision::VisionInstanceConverterConfig make_config()
{
  semantic_vision::VisionInstanceConverterConfig config;
  config.stream_id = "front";
  config.model_name = "yolo26n-seg";
  config.precision = "fp16";
  config.device = "CPU";
  config.source_profile = "848x480x15";
  config.input_size = 640;
  config.source_subsampling_factor = 1;
  config.profile_generation = 7U;
  return config;
}

semantic_vision::ClassManifest make_manifest()
{
  semantic_vision::ClassManifest manifest;
  const semantic_vision::Status status =
    semantic_vision::ClassManifest::load(SEMANTIC_VISION_TEST_CLASS_MANIFEST, manifest);
  if (!status.is_ok()) {
    throw std::runtime_error(status.message());
  }
  return manifest;
}

std_msgs::msg::Header make_header()
{
  std_msgs::msg::Header header;
  header.frame_id = "camera_color_optical_frame";
  header.stamp.sec = 12;
  header.stamp.nanosec = 34U;
  return header;
}

}  // namespace

TEST(VisionInstanceConverterTest, ConvertsObservedInstanceAndCompactMasks)
{
  const semantic_vision::VisionInstanceConverter converter;
  semantic_vision_msgs::msg::VisionInstanceArray output;

  const semantic_vision::Status status = converter.convert(
    make_header(), make_inference(), make_temporal(), make_manifest(), make_config(), output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(output.stream_id, "front");
  EXPECT_EQ(output.frame_id, "camera_color_optical_frame");
  EXPECT_EQ(output.class_manifest_id, "coco80_robot_grasp_v1");
  EXPECT_EQ(output.class_manifest_sha256.size(), 64U);
  EXPECT_EQ(output.active_tracks, 1U);
  EXPECT_EQ(output.source_width, 8U);
  EXPECT_EQ(output.source_profile, "848x480x15");
  EXPECT_EQ(output.source_subsampling_factor, 1U);
  EXPECT_EQ(output.profile_generation, 7U);
  EXPECT_EQ(output.source_height, 6U);
  EXPECT_FLOAT_EQ(output.preprocess_ms, 0.5F);
  EXPECT_FLOAT_EQ(output.infer_ms, 1.5F);
  EXPECT_FLOAT_EQ(output.postprocess_ms, 1.0F);
  EXPECT_FLOAT_EQ(output.total_pipeline_ms, 3.0F);
  EXPECT_TRUE(std::isnan(output.global_change_score));
  ASSERT_EQ(output.instances.size(), 1U);
  const semantic_vision_msgs::msg::VisionInstance & instance = output.instances[0];
  EXPECT_EQ(instance.track_id, 4U);
  EXPECT_EQ(instance.class_id, 41);
  EXPECT_EQ(instance.class_name, "cup");
  EXPECT_FLOAT_EQ(instance.confidence, 0.75F);
  EXPECT_EQ(instance.observed_class_id, 42);
  EXPECT_EQ(instance.observed_class_name, "fork");
  EXPECT_FLOAT_EQ(instance.observed_confidence, 0.65F);
  EXPECT_TRUE(instance.stable);
  EXPECT_EQ(instance.age_frames, 2U);
  EXPECT_EQ(instance.miss_count, 0U);
  EXPECT_TRUE(std::isnan(instance.uncertainty));
  EXPECT_TRUE(std::isnan(instance.change_score));
  EXPECT_TRUE(std::isnan(instance.depth_median_m));
  EXPECT_TRUE(std::isnan(instance.depth_valid_frac));
  EXPECT_TRUE(instance.has_mask);
  EXPECT_EQ(instance.roi_x, 2);
  EXPECT_EQ(instance.roi_y, 1);
  EXPECT_EQ(instance.roi_width, 3U);
  EXPECT_EQ(instance.roi_height, 2U);
  EXPECT_EQ(instance.pre_erosion_mask.width, 3U);
  EXPECT_EQ(instance.pre_erosion_mask.height, 2U);
  EXPECT_EQ(instance.pre_erosion_mask.encoding, "mono8");
  ASSERT_EQ(instance.pre_erosion_mask.data.size(), 6U);
  EXPECT_EQ(instance.pre_erosion_mask.data[0], 255U);
  ASSERT_EQ(instance.eroded_mask.data.size(), 6U);
  EXPECT_EQ(instance.eroded_mask.data[0], 0U);
  EXPECT_EQ(instance.eroded_mask.data[5], 255U);
}

TEST(VisionInstanceConverterTest, CanDisableMasks)
{
  semantic_vision::VisionInstanceConverterConfig config = make_config();
  config.enable_masks = false;
  const semantic_vision::VisionInstanceConverter converter;
  semantic_vision_msgs::msg::VisionInstanceArray output;

  ASSERT_TRUE(
    converter
      .convert(make_header(), make_inference(), make_temporal(), make_manifest(), config, output)
      .is_ok());

  ASSERT_EQ(output.instances.size(), 1U);
  EXPECT_FALSE(output.instances[0].has_mask);
  EXPECT_TRUE(output.instances[0].pre_erosion_mask.data.empty());
  EXPECT_TRUE(output.instances[0].eroded_mask.data.empty());
}

TEST(VisionInstanceConverterTest, RejectsUnobservedSpatialOutputAtomically)
{
  semantic_vision::TemporalFusionResult temporal = make_temporal();
  temporal.instances[0].observed = false;
  semantic_vision_msgs::msg::VisionInstanceArray output;
  output.stream_id = "unchanged";
  const semantic_vision::VisionInstanceConverter converter;

  const semantic_vision::Status status = converter.convert(
    make_header(), make_inference(), temporal, make_manifest(), make_config(), output);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_EQ(output.stream_id, "unchanged");
}

TEST(VisionInstanceConverterTest, RejectsMaskOutsideSourceImage)
{
  semantic_vision::TemporalFusionResult temporal = make_temporal();
  temporal.instances[0].instance.roi_x = 7;
  semantic_vision_msgs::msg::VisionInstanceArray output;
  const semantic_vision::VisionInstanceConverter converter;

  const semantic_vision::Status status = converter.convert(
    make_header(), make_inference(), temporal, make_manifest(), make_config(), output);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_TRUE(output.instances.empty());
}

TEST(VisionInstanceConverterTest, RejectsIncompleteConfig)
{
  semantic_vision::VisionInstanceConverterConfig config = make_config();
  config.stream_id.clear();
  const semantic_vision::VisionInstanceConverter converter;
  semantic_vision_msgs::msg::VisionInstanceArray output;

  const semantic_vision::Status status = converter.convert(
    make_header(), make_inference(), make_temporal(), make_manifest(), config, output);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
}

TEST(VisionInstanceConverterTest, RejectsInvalidSourceMetadata)
{
  semantic_vision::VisionInstanceConverterConfig config = make_config();
  config.source_subsampling_factor = 3;
  const semantic_vision::VisionInstanceConverter converter;
  semantic_vision_msgs::msg::VisionInstanceArray output;

  const semantic_vision::Status status = converter.convert(
    make_header(), make_inference(), make_temporal(), make_manifest(), config, output);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
}
