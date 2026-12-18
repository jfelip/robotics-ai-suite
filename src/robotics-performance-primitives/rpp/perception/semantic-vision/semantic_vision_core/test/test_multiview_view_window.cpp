// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <map>
#include <string>
#include <vector>

#include "semantic_vision_core/multiview_view_window.h"

namespace
{

const std::vector<std::string> kCameras{"front_yp", "front_yn", "back_yp", "back_yn"};

void update(
  semantic_vision::MultiviewViewWindow & window, const std::string & camera, std::int64_t stamp_ns,
  std::uint64_t cohort_id)
{
  bool accepted = false;
  const semantic_vision::Status status =
    window.update(semantic_vision::MultiviewWindowMember{camera, stamp_ns, cohort_id}, accepted);
  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_TRUE(accepted);
}

TEST(MultiviewViewWindow, RequiresOneTemporallyAdmissibleViewPerCamera)
{
  semantic_vision::MultiviewViewWindow window(kCameras, 50.0);
  for (std::size_t index = 0; index + 1U < kCameras.size(); ++index) {
    update(
      window, kCameras[index], 1000000000LL + static_cast<std::int64_t>(index * 10000000U), 4U);
    EXPECT_FALSE(window.select().ready);
  }
  update(window, "back_yn", 1030000000LL, 4U);

  const auto selection = window.select();
  ASSERT_TRUE(selection.ready);
  EXPECT_EQ(selection.members.size(), 4U);
  EXPECT_DOUBLE_EQ(selection.span_ms, 30.0);
}

TEST(MultiviewViewWindow, KeepsBoundedHistoryToSurviveArrivalSkew)
{
  semantic_vision::MultiviewViewWindow window(kCameras, 50.0, 4U);
  update(window, "front_yp", 1000000000LL, 7U);
  update(window, "front_yp", 1500000000LL, 8U);
  update(window, "front_yn", 1010000000LL, 7U);
  update(window, "back_yp", 1020000000LL, 7U);
  update(window, "back_yn", 1030000000LL, 7U);

  const auto selection = window.select();
  ASSERT_TRUE(selection.ready);
  EXPECT_DOUBLE_EQ(selection.span_ms, 30.0);
  EXPECT_EQ(selection.members[0].source_cohort_id, 7U);
}

TEST(MultiviewViewWindow, SelectsNewestAdmissibleCombination)
{
  semantic_vision::MultiviewViewWindow window(kCameras, 50.0, 4U);
  for (const std::string & camera : kCameras) {
    update(window, camera, 1000000000LL, 1U);
    update(window, camera, 2000000000LL, 2U);
  }

  const auto selection = window.select();
  ASSERT_TRUE(selection.ready);
  for (const auto & member : selection.members) {
    EXPECT_EQ(member.source_cohort_id, 2U);
  }
}

TEST(MultiviewViewWindow, RequiresEveryViewToAdvanceAfterRendering)
{
  semantic_vision::MultiviewViewWindow window(kCameras, 50.0, 4U);
  for (const std::string & camera : kCameras) {
    update(window, camera, 1000000000LL, 1U);
  }
  std::map<std::string, std::int64_t> rendered;
  for (const auto & member : window.select().members) {
    rendered[member.camera_id] = member.source_stamp_ns;
  }
  update(window, "front_yp", 2000000000LL, 2U);
  EXPECT_FALSE(window.select_after(rendered).ready);
  update(window, "front_yn", 2010000000LL, 2U);
  update(window, "back_yp", 2020000000LL, 2U);
  update(window, "back_yn", 2030000000LL, 2U);

  const auto selection = window.select_after(rendered);
  ASSERT_TRUE(selection.ready);
  EXPECT_DOUBLE_EQ(selection.span_ms, 30.0);
  for (const auto & member : selection.members) {
    EXPECT_EQ(member.source_cohort_id, 2U);
  }
}

TEST(MultiviewViewWindow, ProgressiveSelectionUsesOneToFourViewsWithoutLimit)
{
  semantic_vision::MultiviewViewWindow window(kCameras, -1.0, 4U);
  update(window, "front_yp", 1000000000LL, 1U);
  auto selection = window.select_latest_available();
  ASSERT_TRUE(selection.ready);
  EXPECT_EQ(selection.members.size(), 1U);
  EXPECT_DOUBLE_EQ(selection.span_ms, 0.0);

  update(window, "front_yn", 11000000000LL, 2U);
  update(window, "back_yp", 21000000000LL, 3U);
  update(window, "back_yn", 31000000000LL, 4U);
  selection = window.select_latest_available();
  ASSERT_TRUE(selection.ready);
  EXPECT_EQ(selection.members.size(), 4U);
  EXPECT_DOUBLE_EQ(selection.span_ms, 30000.0);
}

TEST(MultiviewViewWindow, RejectsUnknownCameraAndDuplicateSample)
{
  semantic_vision::MultiviewViewWindow window(kCameras, 50.0);
  bool accepted = false;
  EXPECT_FALSE(
    window.update(semantic_vision::MultiviewWindowMember{"unknown", 1000000000LL, 1U}, accepted)
      .is_ok());
  ASSERT_TRUE(
    window.update(semantic_vision::MultiviewWindowMember{"front_yp", 1000000000LL, 1U}, accepted)
      .is_ok());
  EXPECT_TRUE(accepted);
  ASSERT_TRUE(
    window.update(semantic_vision::MultiviewWindowMember{"front_yp", 1000000000LL, 1U}, accepted)
      .is_ok());
  EXPECT_FALSE(accepted);
}

}  // namespace
