// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <set>
#include <string>

#include "semantic_vision_core/multiview_marker_retention.h"

namespace
{

semantic_vision::MultiviewMarkerIdentity marker(const std::string & camera, int id)
{
  return semantic_vision::MultiviewMarkerIdentity{camera + "/banana/base_obb", id};
}

TEST(MultiviewMarkerRetention, OneMissIsGraceAndSecondMissExpires)
{
  semantic_vision::MultiviewMarkerRetention retention(2U);
  const auto front = marker("front_yp", 7);
  EXPECT_TRUE(retention.update({front}, "front_yp", false).empty());
  EXPECT_TRUE(retention.update({}, "front_yp", false).empty());
  EXPECT_EQ(retention.active_count(), 1U);

  const auto expired = retention.update({}, "front_yp", false);
  ASSERT_EQ(expired.size(), 1U);
  EXPECT_EQ(expired[0].marker_namespace, front.marker_namespace);
  EXPECT_EQ(expired[0].marker_id, front.marker_id);
  EXPECT_EQ(retention.active_count(), 0U);
}

TEST(MultiviewMarkerRetention, OtherCameraDoesNotAgeMarker)
{
  semantic_vision::MultiviewMarkerRetention retention(2U);
  const auto front = marker("front_yp", 7);
  retention.update({front}, "front_yp", false);
  for (int iteration = 0; iteration < 10; ++iteration) {
    EXPECT_TRUE(retention.update({}, "back_yn", false).empty());
  }
  EXPECT_EQ(retention.active_count(), 1U);
}

TEST(MultiviewMarkerRetention, ReappearanceResetsMissCount)
{
  semantic_vision::MultiviewMarkerRetention retention(2U);
  const auto front = marker("front_yp", 7);
  retention.update({front}, "front_yp", false);
  retention.update({}, "front_yp", false);
  retention.update({front}, "front_yp", false);
  EXPECT_TRUE(retention.update({}, "front_yp", false).empty());
  EXPECT_EQ(retention.active_count(), 1U);
}

TEST(MultiviewMarkerRetention, CameraStallForcesImmediateExpiry)
{
  semantic_vision::MultiviewMarkerRetention retention(2U);
  const auto front = marker("front_yp", 7);
  const auto back = marker("back_yn", 8);
  retention.update({front, back}, "front_yp", false);

  const auto expired = retention.update({back}, "front_yp", true);
  ASSERT_EQ(expired.size(), 1U);
  EXPECT_EQ(expired[0].marker_namespace, front.marker_namespace);
  EXPECT_EQ(retention.active_count(), 1U);
}

}  // namespace
