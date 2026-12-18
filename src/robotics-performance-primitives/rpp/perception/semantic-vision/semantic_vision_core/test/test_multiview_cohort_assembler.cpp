// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "semantic_vision_core/multiview_cohort_assembler.h"

namespace
{

const std::vector<std::string> kCameras{"front_yp", "front_yn", "back_yp", "back_yn"};

void add_camera(
  semantic_vision::MultiviewCohortAssembler & assembler, std::uint64_t cohort_id,
  const std::string & camera, std::int64_t arrival_ms, bool & accepted,
  std::vector<semantic_vision::FinalizedMultiviewCohort> & finalized)
{
  const semantic_vision::Status status =
    assembler.add(cohort_id, camera, arrival_ms, accepted, finalized);
  ASSERT_TRUE(status.is_ok()) << status.message();
}

TEST(MultiviewCohortAssembler, CompletesFourCameraCohortAndRemovesWorkingMemory)
{
  semantic_vision::MultiviewCohortAssembler assembler(kCameras, 100);
  bool accepted = false;
  std::vector<semantic_vision::FinalizedMultiviewCohort> finalized;
  for (std::size_t index = 0; index < kCameras.size(); ++index) {
    add_camera(
      assembler, 8U, kCameras[index], static_cast<std::int64_t>(index), accepted, finalized);
    EXPECT_TRUE(accepted);
    if (index + 1U < kCameras.size()) {
      EXPECT_TRUE(finalized.empty());
    }
  }
  ASSERT_EQ(finalized.size(), 1U);
  EXPECT_EQ(finalized[0].state, semantic_vision::MultiviewCohortState::kComplete);
  EXPECT_TRUE(finalized[0].missing_camera_ids.empty());
  EXPECT_EQ(assembler.pending_cohort_count(), 0U);
}

TEST(MultiviewCohortAssembler, ExpiresPartialAndSingletonCohorts)
{
  semantic_vision::MultiviewCohortAssembler assembler(kCameras, 100);
  bool accepted = false;
  std::vector<semantic_vision::FinalizedMultiviewCohort> finalized;
  add_camera(assembler, 10U, "front_yp", 0, accepted, finalized);
  add_camera(assembler, 10U, "back_yp", 1, accepted, finalized);
  add_camera(assembler, 11U, "front_yn", 20, accepted, finalized);

  const auto expired = assembler.expire(120);
  ASSERT_EQ(expired.size(), 2U);
  EXPECT_EQ(expired[0].state, semantic_vision::MultiviewCohortState::kPartial2);
  EXPECT_EQ(expired[1].state, semantic_vision::MultiviewCohortState::kSingleViewPartial);
  EXPECT_EQ(expired[0].missing_camera_ids.size(), 2U);
  EXPECT_EQ(expired[1].missing_camera_ids.size(), 3U);
  EXPECT_EQ(assembler.pending_cohort_count(), 0U);
}

TEST(MultiviewCohortAssembler, RejectsDuplicateAndLateMembers)
{
  semantic_vision::MultiviewCohortAssembler assembler(kCameras, 10);
  bool accepted = false;
  std::vector<semantic_vision::FinalizedMultiviewCohort> finalized;
  add_camera(assembler, 12U, "front_yp", 0, accepted, finalized);
  EXPECT_TRUE(accepted);
  add_camera(assembler, 12U, "front_yp", 1, accepted, finalized);
  EXPECT_FALSE(accepted);
  ASSERT_EQ(assembler.expire(10).size(), 1U);
  add_camera(assembler, 12U, "back_yn", 11, accepted, finalized);
  EXPECT_FALSE(accepted);
  EXPECT_TRUE(finalized.empty());
  EXPECT_EQ(assembler.pending_cohort_count(), 0U);
}

TEST(MultiviewCohortAssembler, RetainsSequentialMembersUntilFusionCompletes)
{
  semantic_vision::MultiviewCohortAssembler assembler(kCameras, 5000);
  bool accepted = false;
  std::vector<semantic_vision::FinalizedMultiviewCohort> finalized;
  for (std::size_t index = 0; index < kCameras.size(); ++index) {
    add_camera(
      assembler, 14U, kCameras[index], static_cast<std::int64_t>(index * 1000U), accepted,
      finalized);
  }
  ASSERT_EQ(finalized.size(), 1U);
  EXPECT_EQ(finalized[0].state, semantic_vision::MultiviewCohortState::kComplete);
  EXPECT_EQ(assembler.pending_cohort_count(), 0U);
}

TEST(MultiviewCohortAssembler, RejectsUnknownCameraWithoutChangingIdentity)
{
  semantic_vision::MultiviewCohortAssembler assembler(kCameras, 10);
  bool accepted = false;
  std::vector<semantic_vision::FinalizedMultiviewCohort> finalized;
  const semantic_vision::Status status = assembler.add(13U, "wrong_camera", 0, accepted, finalized);
  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_EQ(assembler.pending_cohort_count(), 0U);
}

TEST(MultiviewCohortAssembler, ResetDropsInFlightAndFinalizedCohorts)
{
  semantic_vision::MultiviewCohortAssembler assembler(kCameras, 10);
  bool accepted = false;
  std::vector<semantic_vision::FinalizedMultiviewCohort> finalized;
  add_camera(assembler, 15U, "front_yp", 0, accepted, finalized);
  add_camera(assembler, 16U, "front_yn", 0, accepted, finalized);
  for (const std::string & camera : kCameras) {
    add_camera(assembler, 17U, camera, 0, accepted, finalized);
  }
  assembler.reset();
  EXPECT_EQ(assembler.pending_cohort_count(), 0U);

  add_camera(assembler, 15U, "front_yp", 1, accepted, finalized);
  EXPECT_TRUE(accepted);
  EXPECT_TRUE(finalized.empty());
  add_camera(assembler, 17U, "front_yp", 1, accepted, finalized);
  EXPECT_TRUE(accepted);
}

}  // namespace
