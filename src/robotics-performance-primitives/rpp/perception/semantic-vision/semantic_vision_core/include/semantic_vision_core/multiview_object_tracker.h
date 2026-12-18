// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MULTIVIEW_OBJECT_TRACKER_H_
#define SEMANTIC_VISION_CORE__MULTIVIEW_OBJECT_TRACKER_H_

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "semantic_vision_core/multiview_object_hypothesis.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

enum class MultiviewObjectTrackState
{
  TENTATIVE = 0,
  CONFIRMED,
  COASTING,
};

struct MultiviewObjectTrackerConfig
{
  std::uint32_t confirmation_observations = 2U;
  double maximum_match_distance_m = 0.20;
  std::int64_t coast_timeout_ns = 3000000000LL;
};

struct MultiviewObjectTrack
{
  std::uint64_t track_id = 0U;
  std::uint64_t tracking_epoch = 1U;
  std::string object_name;
  MultiviewObjectTrackState state = MultiviewObjectTrackState::TENTATIVE;
  bool observed_now = false;
  bool grasp_ready = false;
  std::int64_t first_seen_ns = 0;
  std::int64_t last_seen_ns = 0;
  std::uint32_t observation_count = 0U;
  std::uint32_t consecutive_observations = 0U;
  std::uint32_t missed_update_count = 0U;
  double last_match_distance_m = 0.0;
  double position_jitter_m = 0.0;
  double temporal_consistency = 0.0;
  std::string color_name = "unknown";
  cv::Vec3b representative_rgb{0U, 0U, 0U};
  float color_confidence = 0.0F;
  std::vector<std::string> recent_color_names;
  MultiviewObjectHypothesis latest_hypothesis;
};

struct MultiviewObjectTrackerUpdate
{
  std::uint64_t tracking_epoch = 1U;
  bool reset_occurred = false;
  std::vector<MultiviewObjectTrack> tracks;
  std::vector<std::uint64_t> expired_track_ids;
};

class MultiviewObjectTracker
{
public:
  explicit MultiviewObjectTracker(
    const MultiviewObjectTrackerConfig & config = MultiviewObjectTrackerConfig());

  Status update(
    std::int64_t update_time_ns, const std::vector<MultiviewObjectHypothesis> & hypotheses,
    MultiviewObjectTrackerUpdate & output);

  void reset();
  std::uint64_t tracking_epoch() const;

private:
  std::string next_object_name(const std::string & class_name);
  void update_track(
    MultiviewObjectTrack & track, const MultiviewObjectHypothesis & hypothesis,
    std::int64_t update_time_ns, double match_distance_m);
  void update_color(MultiviewObjectTrack & track, const MultiviewObjectHypothesis & hypothesis);
  void fill_output(
    const std::vector<std::uint64_t> & expired_track_ids, MultiviewObjectTrackerUpdate & output);

  MultiviewObjectTrackerConfig config_;
  std::map<std::uint64_t, MultiviewObjectTrack> tracks_;
  std::map<std::string, std::uint32_t> class_name_counters_;
  std::uint64_t next_track_id_ = 1U;
  std::uint64_t tracking_epoch_ = 1U;
  std::int64_t last_update_time_ns_ = -1;
  bool reset_pending_ = true;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MULTIVIEW_OBJECT_TRACKER_H_
