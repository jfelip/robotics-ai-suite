// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>
#include <tsdf_esdf_ros/live_camera_configuration.hpp>

namespace
{

tsdf_esdf_ros::LiveCameraConfiguration validConfiguration()
{
  tsdf_esdf_ros::LiveCameraConfiguration config;
  config.camera_ids = {"front_yn", "front_yp", "back_yn", "back_yp"};
  config.grid_nx = 32u;
  config.grid_ny = 32u;
  config.grid_nz = 16u;
  config.voxel_size_m = 0.1f;
  config.grid_frame_id = "base";
  config.tsdf_truncation_distance_m = 0.2f;
  config.depth_scale_m = 0.001f;
  config.max_skew_nanoseconds = 200000000u;
  config.max_image_age_nanoseconds = 1000000000u;
  config.max_tf_age_nanoseconds = 500000000u;
  config.queue_capacity = 4u;
  config.cache_generation = 1u;
  config.calibration_generation = 1u;
  config.provider_instance = "usb";
  config.provider_instance_id = 1u;
  config.provider_epoch = 1u;
  return config;
}

}  // namespace

TEST(LiveCameraConfiguration, AcceptsValidatedConfiguration)
{
  EXPECT_NO_THROW(validConfiguration().validate());
}

TEST(LiveCameraConfiguration, AcceptsThreeConfiguredCameras)
{
  auto config = validConfiguration();
  config.camera_ids = {"front_yn", "front_yp", "back_yn"};
  EXPECT_NO_THROW(config.validate());
}

TEST(LiveCameraConfiguration, RejectsInvalidScalarAndIdentityValues)
{
  auto config = validConfiguration();
  config.grid_nx = 0u;
  EXPECT_THROW(config.validate(), std::invalid_argument);

  config = validConfiguration();
  config.voxel_size_m = -0.1f;
  EXPECT_THROW(config.validate(), std::invalid_argument);

  config = validConfiguration();
  config.queue_capacity = 0u;
  EXPECT_THROW(config.validate(), std::invalid_argument);

  config = validConfiguration();
  config.camera_ids[1] = config.camera_ids[0];
  EXPECT_THROW(config.validate(), std::invalid_argument);

  config = validConfiguration();
  config.provider_instance.clear();
  EXPECT_THROW(config.validate(), std::invalid_argument);
}

TEST(LiveCameraConfiguration, RejectsNonFiniteProcessingValues)
{
  auto config = validConfiguration();
  config.depth_scale_m = std::numeric_limits<float>::quiet_NaN();
  EXPECT_THROW(config.validate(), std::invalid_argument);

  config = validConfiguration();
  config.origin_x_m = std::numeric_limits<float>::infinity();
  EXPECT_THROW(config.validate(), std::invalid_argument);
}
