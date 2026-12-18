// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/multiview_object_tracker.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <set>
#include <sstream>
#include <utility>

#include "semantic_vision_core/multiview_object_color.h"

namespace semantic_vision
{
namespace
{

struct MatchCandidate
{
  double distance_m = 0.0;
  std::uint64_t track_id = 0U;
  std::size_t hypothesis_index = 0U;
};

bool eligible(const MultiviewObjectHypothesis & hypothesis)
{
  return hypothesis.geometry_valid && !hypothesis.association_ambiguous &&
         !hypothesis.identity_unresolved && hypothesis.class_id >= 0 &&
         !hypothesis.class_name.empty();
}

bool finite_position(const cv::Vec3d & position)
{
  return std::isfinite(position[0]) && std::isfinite(position[1]) && std::isfinite(position[2]);
}

double centroid_distance(
  const MultiviewObjectHypothesis & first, const MultiviewObjectHypothesis & second)
{
  return cv::norm(first.arithmetic_centroid - second.arithmetic_centroid);
}

bool candidate_less(const MatchCandidate & first, const MatchCandidate & second)
{
  if (first.distance_m != second.distance_m) {
    return first.distance_m < second.distance_m;
  }
  if (first.track_id != second.track_id) {
    return first.track_id < second.track_id;
  }
  return first.hypothesis_index < second.hypothesis_index;
}

std::string normalized_class_name(const std::string & class_name)
{
  std::string result = class_name;
  for (char & character : result) {
    if (character == ' ' || character == '/') {
      character = '_';
    }
  }
  return result;
}

}  // namespace

MultiviewObjectTracker::MultiviewObjectTracker(const MultiviewObjectTrackerConfig & config)
: config_(config)
{
}

Status MultiviewObjectTracker::update(
  std::int64_t update_time_ns, const std::vector<MultiviewObjectHypothesis> & hypotheses,
  MultiviewObjectTrackerUpdate & output)
{
  output = MultiviewObjectTrackerUpdate();
  if (
    config_.confirmation_observations == 0U || !std::isfinite(config_.maximum_match_distance_m) ||
    config_.maximum_match_distance_m <= 0.0 || config_.coast_timeout_ns < 0) {
    return Status::error(StatusCode::kInvalidArgument, "invalid multiview tracker configuration");
  }
  if (update_time_ns < 0 || (last_update_time_ns_ >= 0 && update_time_ns < last_update_time_ns_)) {
    return Status::error(
      StatusCode::kInvalidArgument,
      "multiview tracker update time must be nonnegative and monotonic");
  }
  for (const MultiviewObjectHypothesis & hypothesis : hypotheses) {
    if (eligible(hypothesis) && !finite_position(hypothesis.arithmetic_centroid)) {
      return Status::error(
        StatusCode::kInvalidArgument, "eligible multiview hypothesis has a non-finite centroid");
    }
  }

  std::vector<MatchCandidate> candidates;
  for (const auto & track_entry : tracks_) {
    const MultiviewObjectTrack & track = track_entry.second;
    for (std::size_t index = 0U; index < hypotheses.size(); ++index) {
      const MultiviewObjectHypothesis & hypothesis = hypotheses[index];
      if (!eligible(hypothesis) || hypothesis.class_id != track.latest_hypothesis.class_id) {
        continue;
      }
      const double distance_m = centroid_distance(track.latest_hypothesis, hypothesis);
      if (distance_m <= config_.maximum_match_distance_m) {
        candidates.push_back({distance_m, track.track_id, index});
      }
    }
  }
  std::sort(candidates.begin(), candidates.end(), candidate_less);

  std::set<std::uint64_t> matched_tracks;
  std::set<std::size_t> matched_hypotheses;
  for (const MatchCandidate & candidate : candidates) {
    if (
      matched_tracks.count(candidate.track_id) != 0U ||
      matched_hypotheses.count(candidate.hypothesis_index) != 0U) {
      continue;
    }
    update_track(
      tracks_.at(candidate.track_id), hypotheses[candidate.hypothesis_index], update_time_ns,
      candidate.distance_m);
    matched_tracks.insert(candidate.track_id);
    matched_hypotheses.insert(candidate.hypothesis_index);
  }

  std::vector<std::uint64_t> expired_track_ids;
  for (auto iterator = tracks_.begin(); iterator != tracks_.end();) {
    MultiviewObjectTrack & track = iterator->second;
    if (matched_tracks.count(track.track_id) != 0U) {
      ++iterator;
      continue;
    }
    track.observed_now = false;
    track.grasp_ready = false;
    track.consecutive_observations = 0U;
    ++track.missed_update_count;
    const bool tentative = track.state == MultiviewObjectTrackState::TENTATIVE;
    const bool timed_out = update_time_ns - track.last_seen_ns > config_.coast_timeout_ns;
    if (tentative || timed_out) {
      expired_track_ids.push_back(track.track_id);
      iterator = tracks_.erase(iterator);
      continue;
    }
    track.state = MultiviewObjectTrackState::COASTING;
    track.temporal_consistency =
      static_cast<double>(track.observation_count) /
      static_cast<double>(track.observation_count + track.missed_update_count);
    ++iterator;
  }

  for (std::size_t index = 0U; index < hypotheses.size(); ++index) {
    if (matched_hypotheses.count(index) != 0U || !eligible(hypotheses[index])) {
      continue;
    }
    MultiviewObjectTrack track;
    track.track_id = next_track_id_++;
    track.tracking_epoch = tracking_epoch_;
    track.first_seen_ns = update_time_ns;
    track.last_seen_ns = update_time_ns;
    track.observation_count = 1U;
    track.consecutive_observations = 1U;
    track.observed_now = true;
    track.latest_hypothesis = hypotheses[index];
    track.temporal_consistency = 1.0;
    update_color(track, hypotheses[index]);
    if (config_.confirmation_observations <= 1U) {
      track.state = MultiviewObjectTrackState::CONFIRMED;
      track.grasp_ready = true;
    }
    tracks_.emplace(track.track_id, std::move(track));
  }

  for (auto & entry : tracks_) {
    MultiviewObjectTrack & track = entry.second;
    if (track.state == MultiviewObjectTrackState::CONFIRMED && track.object_name.empty()) {
      track.object_name = next_object_name(track.latest_hypothesis.class_name);
    }
  }

  last_update_time_ns_ = update_time_ns;
  fill_output(expired_track_ids, output);
  reset_pending_ = false;
  return Status::ok();
}

void MultiviewObjectTracker::reset()
{
  tracks_.clear();
  class_name_counters_.clear();
  ++tracking_epoch_;
  last_update_time_ns_ = -1;
  reset_pending_ = true;
}

std::uint64_t MultiviewObjectTracker::tracking_epoch() const { return tracking_epoch_; }

std::string MultiviewObjectTracker::next_object_name(const std::string & class_name)
{
  const std::string normalized = normalized_class_name(class_name);
  const std::uint32_t number = ++class_name_counters_[normalized];
  std::ostringstream stream;
  stream << normalized << '_' << std::setfill('0') << std::setw(2) << number;
  return stream.str();
}

void MultiviewObjectTracker::update_track(
  MultiviewObjectTrack & track, const MultiviewObjectHypothesis & hypothesis,
  std::int64_t update_time_ns, double match_distance_m)
{
  const double previous_jitter_squared = track.position_jitter_m * track.position_jitter_m;
  const double residual_squared = match_distance_m * match_distance_m;
  track.position_jitter_m = std::sqrt(0.8 * previous_jitter_squared + 0.2 * residual_squared);
  track.last_match_distance_m = match_distance_m;
  track.last_seen_ns = update_time_ns;
  ++track.observation_count;
  ++track.consecutive_observations;
  track.observed_now = true;
  track.latest_hypothesis = hypothesis;
  update_color(track, hypothesis);
  if (track.observation_count >= config_.confirmation_observations) {
    track.state = MultiviewObjectTrackState::CONFIRMED;
  }
  track.grasp_ready = track.state == MultiviewObjectTrackState::CONFIRMED;
  track.temporal_consistency =
    static_cast<double>(track.observation_count) /
    static_cast<double>(track.observation_count + track.missed_update_count);
}

void MultiviewObjectTracker::update_color(
  MultiviewObjectTrack & track, const MultiviewObjectHypothesis & hypothesis)
{
  MultiviewObjectColor observation;
  const Status status = characterize_multiview_object_color(hypothesis, observation);
  if (!status.is_ok() || observation.name == "unknown") {
    return;
  }
  track.representative_rgb = observation.rgb;
  track.recent_color_names.push_back(observation.name);
  if (track.recent_color_names.size() > 5U) {
    track.recent_color_names.erase(track.recent_color_names.begin());
  }
  std::map<std::string, std::size_t> counts;
  for (const std::string & name : track.recent_color_names) {
    ++counts[name];
  }
  std::string best_name = observation.name;
  std::size_t best_count = counts[best_name];
  for (const auto & entry : counts) {
    if (entry.second > best_count) {
      best_name = entry.first;
      best_count = entry.second;
    }
  }
  track.color_name = best_name;
  track.color_confidence = static_cast<float>(
    static_cast<double>(best_count) / static_cast<double>(track.recent_color_names.size()));
}

void MultiviewObjectTracker::fill_output(
  const std::vector<std::uint64_t> & expired_track_ids, MultiviewObjectTrackerUpdate & output)
{
  output.tracking_epoch = tracking_epoch_;
  output.reset_occurred = reset_pending_;
  output.expired_track_ids = expired_track_ids;
  for (const auto & entry : tracks_) {
    output.tracks.push_back(entry.second);
  }
}

}  // namespace semantic_vision
