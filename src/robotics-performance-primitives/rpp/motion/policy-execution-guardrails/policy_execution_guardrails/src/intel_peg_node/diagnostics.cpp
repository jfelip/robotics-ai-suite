// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <mutex>
#include <numeric>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <policy_execution_guardrails_msgs/msg/constraint_influence.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "intel_peg_node.hpp"
#include "node_utils.hpp"

namespace policy_execution_guardrails {
namespace {

using diagnostic_msgs::msg::DiagnosticStatus;
using intel_peg::CollisionRowIdentity;
using intel_peg::FclCollisionRows;
using intel_peg::PegSolveResult;
using visualization_msgs::msg::Marker;

void AddValue(std::vector<diagnostic_msgs::msg::KeyValue> *values,
              const std::string &key, const std::string &value) {
  diagnostic_msgs::msg::KeyValue item;
  item.key = key;
  item.value = value;
  values->push_back(std::move(item));
}

std::string FormatDouble(const double value, const int precision) {
  if (!std::isfinite(value)) {
    return std::string("inf");
  }
  std::ostringstream value_stream;
  value_stream << std::fixed << std::setprecision(precision) << value;
  return value_stream.str();
}

void AppendMetric(std::ostream &metrics, const char *name,
                  const std::string &value,
                  const std::string &standard_deviation = "",
                  const std::string &p99 = "") {
  metrics << "  " << std::left << std::setw(32) << name << std::right
          << std::setw(16) << value << std::setw(16) << standard_deviation
          << std::setw(16) << p99 << "\n";
}

void AppendStatisticsMetric(std::ostream &metrics, const char *name,
                            const double mean, const double standard_deviation,
                            const double p99, const int precision) {
  AppendMetric(metrics, name, FormatDouble(mean, precision),
               FormatDouble(standard_deviation, precision),
               FormatDouble(p99, precision));
}

// Nearest-rank 99th percentile of an ascending, nonempty sample.
double Percentile99(const std::vector<double> &sorted_values) {
  const std::size_t p99_index = static_cast<std::size_t>(
      std::ceil(0.99 * static_cast<double>(sorted_values.size())) - 1.0);
  return sorted_values[std::min(p99_index, sorted_values.size() - 1)];
}

double PopulationStandardDeviation(const std::vector<double> &values,
                                   const double mean) {
  double variance = 0.0;
  for (const double value : values) {
    const double delta = value - mean;
    variance += delta * delta;
  }
  return std::sqrt(variance / static_cast<double>(values.size()));
}

geometry_msgs::msg::Point RowPoint(const Eigen::MatrixXd &points,
                                   const int row) {
  geometry_msgs::msg::Point point;
  point.x = points(row, 0);
  point.y = points(row, 1);
  point.z = points(row, 2);
  return point;
}

Marker MakeMarker(const std::string &frame_id, const rclcpp::Time &stamp,
                  const char *name_space, const int id,
                  const std::int32_t action) {
  Marker marker;
  marker.header.frame_id = frame_id;
  marker.header.stamp = stamp;
  marker.ns = name_space;
  marker.id = id;
  marker.action = action;
  return marker;
}

Marker MakeWitnessSphere(const std::string &frame_id, const rclcpp::Time &stamp,
                         const char *name_space, const int id,
                         const geometry_msgs::msg::Point &position,
                         const bool robot_side) {
  Marker sphere = MakeMarker(frame_id, stamp, name_space, id, Marker::ADD);
  sphere.type = Marker::SPHERE;
  sphere.pose.position = position;
  sphere.pose.orientation.w = 1.0;
  sphere.scale.x = 0.01;
  sphere.scale.y = 0.01;
  sphere.scale.z = 0.01;
  // Robot witnesses are blue, obstacle witnesses red.
  if (robot_side) {
    sphere.color.b = 1.0;
  } else {
    sphere.color.r = 1.0;
  }
  sphere.color.a = 1.0;
  return sphere;
}

} // namespace

void IntelPegNode::PublishState() {
  bool enabled = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    enabled = active_ && !deactivation_ramp_active_;
  }
  state_publisher_->publish(std_msgs::msg::Bool().set__data(enabled));
}

void IntelPegNode::PublishDiagnostics() {
  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = now();
  DiagnosticStatus status;
  status.name = std::string(get_fully_qualified_name()) + "/intel_peg";
  status.hardware_id = "intel_peg";
  const DiagnosticsSnapshot snapshot = CaptureDiagnosticsSnapshot();
  const PegSolveResult &result = snapshot.result;
  const bool healthy = snapshot.active && snapshot.has_joint_state &&
                       snapshot.active_source != CommandSource::kNone &&
                       snapshot.has_result && snapshot.attachment_state_valid &&
                       result.primary_converged && result.cbf_converged;
  status.level = healthy ? DiagnosticStatus::OK : DiagnosticStatus::WARN;
  status.message = healthy ? "running" : "waiting or safety limited";
  if (!snapshot.attachment_state_valid) {
    status.level = snapshot.has_motion_output ? DiagnosticStatus::ERROR
                                              : DiagnosticStatus::WARN;
    status.message = snapshot.attachment_state_message;
  }
  AppendInputValues(snapshot, &status.values);
  const CollisionModelCounts counts = ReadCollisionModelCounts();
  AddValue(&status.values, "robot_collision_geometries",
           std::to_string(counts.robot_geometries));
  AddValue(&status.values, "static_fcl_obstacles",
           std::to_string(counts.static_obstacles));
  AddValue(&status.values, "fcl_environment_pairs",
           std::to_string(counts.environment_pairs));
  AddValue(&status.values, "fcl_self_pairs", std::to_string(counts.self_pairs));
  AppendSolverValues(snapshot, &status.values);
  AppendEsdfValues(&status.values);
  AppendRecoveryValues(result, &status.values);
  AppendCollisionRowValues(result, &status.values);
  const RuntimeStatistics stats = ComputeRuntimeStatistics();
  AppendRuntimeStatisticsValues(stats, &status.values);
  PrintRuntimeMetrics(snapshot, ReadCollisionModelCounts(), stats);
  message.status.push_back(std::move(status));
  diagnostics_publisher_->publish(std::move(message));
}

IntelPegNode::DiagnosticsSnapshot IntelPegNode::CaptureDiagnosticsSnapshot() {
  DiagnosticsSnapshot snapshot;
  std::lock_guard<std::mutex> lock(state_mutex_);
  snapshot.result = last_result_;
  snapshot.solve_duration_ms = last_solve_duration_ms_;
  snapshot.active = active_;
  snapshot.has_joint_state = has_joint_state_;
  snapshot.has_twist = has_twist_;
  snapshot.has_joint_velocity = has_joint_velocity_;
  snapshot.has_result = has_result_;
  snapshot.attachment_state_valid = attachment_state_valid_;
  snapshot.attachment_state_message = attachment_state_message_;
  snapshot.attachment_snapshot_generation = attachment_snapshot_generation_;
  snapshot.attachment_evaluated_generation = attachment_evaluated_generation_;
  snapshot.attachment_state_remaining_sec = attachment_state_remaining_sec_;
  snapshot.has_motion_output = has_motion_output_;
  snapshot.active_source = active_command_source_;
  snapshot.source_transition_count = source_transition_count_;
  return snapshot;
}

IntelPegNode::CollisionModelCounts IntelPegNode::ReadCollisionModelCounts() {
  std::lock_guard<std::mutex> lock(collision_mutex_);
  CollisionModelCounts counts;
  counts.robot_geometries = collision_checker_.robot_geometry_count();
  counts.static_obstacles = collision_checker_.obstacle_count();
  counts.environment_pairs = collision_checker_.EnvironmentPairCount();
  counts.self_pairs = collision_checker_.SelfPairCount();
  return counts;
}

void IntelPegNode::AppendInputValues(const DiagnosticsSnapshot &snapshot,
                                     DiagnosticValues *values) const {
  AddValue(values, "active", BoolString(snapshot.active));
  AddValue(values, "has_joint_state", BoolString(snapshot.has_joint_state));
  AddValue(values, "attachment_state_valid",
           BoolString(snapshot.attachment_state_valid));
  AddValue(values, "attachment_state_message",
           snapshot.attachment_state_message);
  AddValue(values, "attachment_snapshot_generation",
           std::to_string(snapshot.attachment_snapshot_generation));
  AddValue(values, "attachment_evaluated_generation",
           std::to_string(snapshot.attachment_evaluated_generation));
  AddValue(values, "attachment_state_remaining_sec",
           std::to_string(snapshot.attachment_state_remaining_sec));
  AddValue(values, "joint_state_topic", params_.interfaces.joint_state_topic);
  AddValue(values, "has_twist", BoolString(snapshot.has_twist));
  AddValue(values, "has_joint_velocity", BoolString(snapshot.has_joint_velocity));
  AddValue(values, "configured_input_mode",
           InputModeName(params_.control.input_mode));
  AddValue(values, "active_command_source",
           CommandSourceName(snapshot.active_source));
  AddValue(values, "source_transition_count",
           std::to_string(snapshot.source_transition_count));
}

void IntelPegNode::AppendSolverValues(const DiagnosticsSnapshot &snapshot,
                                      DiagnosticValues *values) const {
  const PegSolveResult &result = snapshot.result;
  AddValue(values, "solve_duration_ms",
           std::to_string(snapshot.solve_duration_ms));
  AddValue(values, "control_ticks", std::to_string(control_tick_count_.load()));
  AddValue(values, "output_publishes",
           std::to_string(output_publish_count_.load()));
  AddValue(values, "primary_converged", BoolString(result.primary_converged));
  AddValue(values, "cbf_converged", BoolString(result.cbf_converged));
  AddValue(values, "primary_status", result.status);
  AddValue(values, "cbf_status", result.cbf_status);
}

void IntelPegNode::AppendEsdfValues(DiagnosticValues *values) const {
  AddValue(values, "esdf_enabled", BoolString(enable_esdf_subscription_.load()));
  const auto esdf_generation = esdf_buffer_->Acquire();
  AddValue(values, "esdf_has_generation", BoolString(esdf_generation != nullptr));
  AddValue(values, "esdf_active_instance",
           esdf_generation ? esdf_generation->field_instance_id : "");
  AddValue(values, "esdf_active_sequence",
           esdf_generation ? std::to_string(esdf_generation->product_sequence)
                           : "0");
  AddValue(values, "esdf_products_accepted",
           std::to_string(esdf_products_accepted_.load()));
  AddValue(values, "esdf_products_rejected_for_validation",
           std::to_string(esdf_products_rejected_for_validation_.load()));
}

void IntelPegNode::AppendRecoveryValues(const PegSolveResult &result,
                                        DiagnosticValues *values) const {
  AddValue(values, "clearance_violation", BoolString(result.clearance_violation));
  AddValue(values, "recovery_active", BoolString(recovery_active_));
  AddValue(values, "escape_velocity_valid",
           BoolString(result.escape_velocity_valid));
  const double duration_sec = params_.recovery.duration_sec;
  if (recovery_active_ && duration_sec > 0.0) {
    const double elapsed = std::chrono::duration<double>(
                               std::chrono::steady_clock::now() -
                               recovery_start_time_)
                               .count();
    AddValue(values, "recovery_remaining_sec",
             std::to_string(std::max(0.0, duration_sec - elapsed)));
  }
}

void IntelPegNode::AppendCollisionRowValues(const PegSolveResult &result,
                                            DiagnosticValues *values) const {
  AddValue(values, "active_constraints",
           std::to_string(result.active_constraints));
  AddValue(values, "min_collision_distance",
           std::to_string(result.min_collision_distance));
  AddValue(values, "min_env_distance", std::to_string(result.min_env_distance));
  AddValue(values, "min_self_distance", std::to_string(result.min_self_distance));
  AddValue(values, "min_esdf_distance", std::to_string(result.min_esdf_distance));
  AddValue(values, "collision_rows_refreshed",
           BoolString(result.collision_rows_refreshed));
  AddValue(values, "env_pairs_refreshed",
           std::to_string(result.env_pairs_refreshed));
  AddValue(values, "self_pairs_refreshed",
           std::to_string(result.self_pairs_refreshed));
  AddValue(values, "cached_collision_rows",
           std::to_string(result.cached_collision_rows));
  AddValue(values, "esdf_rows_filtered_for_persistence",
           std::to_string(result.esdf_rows_filtered_for_persistence));
  AddValue(values, "esdf_products_rejected_for_mask",
           std::to_string(esdf_products_rejected_for_mask_.load()));
  AddValue(values, "esdf_products_rejected_for_stale",
           std::to_string(esdf_products_rejected_for_stale_.load()));
  AddValue(values, "max_collision_row_age",
           std::to_string(result.max_collision_row_age));
  AddValue(values, "collision_refresh_cycle_complete",
           BoolString(result.collision_refresh_cycle_complete));
}

IntelPegNode::RuntimeStatistics IntelPegNode::ComputeRuntimeStatistics() {
  RuntimeStatistics stats;
  stats.joint_state = ComputeFrequencyStats(joint_state_times_);
  stats.twist = ComputeFrequencyStats(twist_times_);
  stats.joint_velocity = ComputeFrequencyStats(joint_velocity_times_);
  stats.esdf = ComputeFrequencyStats(esdf_times_);
  stats.control = ComputeFrequencyStats(control_tick_times_);
  stats.output = ComputeFrequencyStats(output_publish_times_);
  stats.solve_duration = ComputeMetricStats(solve_duration_times_);
  return stats;
}

void IntelPegNode::AppendRuntimeStatisticsValues(
    const RuntimeStatistics &stats, DiagnosticValues *values) const {
  const auto append = [values](const std::string &name, const double mean,
                               const double standard_deviation,
                               const double p99, const int precision) {
    AddValue(values, name + "_mean", FormatDouble(mean, precision));
    AddValue(values, name + "_std", FormatDouble(standard_deviation, precision));
    AddValue(values, name + "_p99", FormatDouble(p99, precision));
  };
  const auto append_frequency = [&append](const std::string &name,
                                          const FrequencyStats &frequency) {
    append(name, frequency.mean_hz, frequency.std_hz, frequency.p99_hz, 2);
  };
  AddValue(values, "stats_window_sec", FormatDouble(kStatsWindowSec, 3));
  append_frequency("joint_state_freq_hz", stats.joint_state);
  append_frequency("twist_freq_hz", stats.twist);
  append_frequency("joint_velocity_freq_hz", stats.joint_velocity);
  append_frequency("esdf_freq_hz", stats.esdf);
  append_frequency("control_freq_hz", stats.control);
  append_frequency("output_freq_hz", stats.output);
  append("solve_ms", stats.solve_duration.mean, stats.solve_duration.std,
         stats.solve_duration.p99, 4);
  AddValue(values, "solve_ms_samples",
           std::to_string(stats.solve_duration.window));
}

void IntelPegNode::PrintRuntimeMetrics(const DiagnosticsSnapshot &snapshot,
                                       const CollisionModelCounts &counts,
                                       const RuntimeStatistics &stats) {
  const FrequencyStats &control = stats.control;
  const FrequencyStats &output = stats.output;
  const FrequencyStats &joint_state = stats.joint_state;
  const FrequencyStats &twist = stats.twist;
  const FrequencyStats &joint_velocity = stats.joint_velocity;
  const FrequencyStats &esdf = stats.esdf;
  const MetricStats &solve_duration = stats.solve_duration;
  const auto append_frequency = [](std::ostream &metrics, const char *name,
                                   const FrequencyStats &stats) {
    AppendStatisticsMetric(metrics, name, stats.mean_hz, stats.std_hz,
                           stats.p99_hz, 2);
  };
  const PegSolveResult &result = snapshot.result;
  std::ostringstream metrics;
  metrics << "Runtime metrics (window=" << kStatsWindowSec << " sec):\n"
          << "  " << std::left << std::setw(32) << "metric" << std::right
          << std::setw(16) << "value" << std::setw(16) << "std"
          << std::setw(16) << "p99\n";
  metrics << "  " << std::string(80, '-') << "\n";
  AppendMetric(metrics, "active", BoolString(snapshot.active));
  append_frequency(metrics, "joint_state_freq_hz", joint_state);
  append_frequency(metrics, "twist_freq_hz", twist);
  append_frequency(metrics, "joint_velocity_freq_hz", joint_velocity);
  AppendMetric(metrics, "active_command_source",
               CommandSourceName(snapshot.active_source));
  append_frequency(metrics, "esdf_freq_hz", esdf);
  append_frequency(metrics, "control_freq_hz", control);
  append_frequency(metrics, "output_freq_hz", output);
  AppendStatisticsMetric(metrics, "solve_ms", solve_duration.mean,
                         solve_duration.std, solve_duration.p99, 3);
  AppendMetric(metrics, "primary_converged", BoolString(result.primary_converged));
  AppendMetric(metrics, "cbf_converged", BoolString(result.cbf_converged));
  AppendMetric(metrics, "active_rows", std::to_string(result.active_constraints));
  AppendMetric(metrics, "min_distance_m",
               FormatDouble(result.min_collision_distance, 4));
  AppendMetric(metrics, "cached_rows",
               std::to_string(result.cached_collision_rows));
  AppendMetric(metrics, "env_candidate_pairs",
               std::to_string(result.env_candidate_pairs));
  AppendMetric(metrics, "env_exact_queries",
               std::to_string(result.env_exact_queries));
  AppendMetric(metrics, "self_candidate_pairs",
               std::to_string(result.self_candidate_pairs));
  AppendMetric(metrics, "self_exact_queries",
               std::to_string(result.self_exact_queries));
  AppendMetric(metrics, "robot_geometries",
               std::to_string(counts.robot_geometries));
  AppendMetric(metrics, "static_obstacles",
               std::to_string(counts.static_obstacles));
  AppendMetric(metrics, "env_pairs", std::to_string(counts.environment_pairs));
  AppendMetric(metrics, "self_pairs", std::to_string(counts.self_pairs));
  std::cout << metrics.str() << std::flush;
}

void IntelPegNode::RecordFrequencySample(std::deque<SteadyTimePoint> *samples) {
  std::lock_guard<std::mutex> lock(metrics_mutex_);
  const auto now = std::chrono::steady_clock::now();
  samples->push_back(now);
  while (samples->size() > 1 &&
         std::chrono::duration<double>(now - samples->front()).count() >
             kStatsWindowSec) {
    samples->pop_front();
  }
}

IntelPegNode::FrequencyStats IntelPegNode::ComputeFrequencyStats(
    const std::deque<SteadyTimePoint> &samples) {
  SteadyTimePoint first;
  SteadyTimePoint last;
  std::size_t sample_count = 0;
  std::vector<double> frequencies;
  {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    if (samples.size() < 2) {
      return {};
    }
    first = samples.front();
    last = samples.back();
    sample_count = samples.size();
    frequencies.reserve(samples.size() - 1);
    auto previous = samples.begin();
    for (auto current = std::next(previous); current != samples.end();
         ++current, ++previous) {
      const double period =
          std::chrono::duration<double>(*current - *previous).count();
      if (period > 0.0) {
        frequencies.push_back(1.0 / period);
      }
    }
  }
  if (frequencies.empty()) {
    return {};
  }
  // The arithmetic mean of reciprocal periods overstates throughput when
  // callbacks arrive in bursts after scheduler delays. Use the window's
  // total elapsed time for the actual average rate; retain instantaneous
  // periods for jitter and tail metrics below.
  const double elapsed_sec = std::chrono::duration<double>(last - first).count();
  const double mean = elapsed_sec > 0.0
                          ? static_cast<double>(sample_count - 1) / elapsed_sec
                          : 0.0;
  const double standard_deviation =
      PopulationStandardDeviation(frequencies, mean);
  std::sort(frequencies.begin(), frequencies.end());
  return {mean, standard_deviation, Percentile99(frequencies),
          frequencies.size()};
}

void IntelPegNode::RecordDurationSample(const double duration_ms) {
  std::lock_guard<std::mutex> lock(metrics_mutex_);
  const auto now = std::chrono::steady_clock::now();
  solve_duration_times_.emplace_back(now, duration_ms);
  while (solve_duration_times_.size() > 1 &&
         std::chrono::duration<double>(now - solve_duration_times_.front().first)
                 .count() > kStatsWindowSec) {
    solve_duration_times_.pop_front();
  }
}

IntelPegNode::MetricStats IntelPegNode::ComputeMetricStats(
    const std::deque<std::pair<SteadyTimePoint, double>> &samples) {
  std::vector<double> values;
  {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    if (samples.empty()) {
      return {};
    }
    values.reserve(samples.size());
    for (const auto &sample : samples) {
      values.push_back(sample.second);
    }
  }
  const double mean = std::accumulate(values.begin(), values.end(), 0.0) /
                      static_cast<double>(values.size());
  const double standard_deviation = PopulationStandardDeviation(values, mean);
  std::sort(values.begin(), values.end());
  return {mean, standard_deviation, Percentile99(values), values.size()};
}

void IntelPegNode::SnapshotCollisionRows(
    FclCollisionRows *rows, std::vector<std::string> *obstacle_names) {
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    *rows = last_rows_;
  }
  // Names are append-only after startup. Snapshot after rows, without nesting
  // the collision and state locks used by the control thread.
  std::lock_guard<std::mutex> lock(collision_mutex_);
  *obstacle_names = obstacle_names_;
}

void IntelPegNode::PublishInfluences() {
  FclCollisionRows rows;
  std::vector<std::string> obstacle_names;
  SnapshotCollisionRows(&rows, &obstacle_names);
  policy_execution_guardrails_msgs::msg::ConstraintInfluenceArray message;
  message.header.stamp = now();
  message.header.frame_id = params_.robot.base_frame;
  for (int index = 0; index < rows.distances.size(); ++index) {
    const double distance = rows.distances[index];
    if (!std::isfinite(distance)) {
      continue;
    }
    CollisionRowIdentity identity;
    try {
      identity = intel_peg::DescribeCollisionRow(rows, index, source_links_,
                                                 obstacle_names);
    } catch (const std::exception &error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "Invalid collision influence identity: %s",
                            error.what());
      return;
    }
    const bool is_self = identity.constraint_type == "self_collision";
    const bool is_esdf = identity.constraint_type == "esdf";
    const double influence_distance =
        is_esdf ? params_.solver.controller.esdf_influence_distance
                : (is_self ? params_.collision.self_influence_distance
                           : params_.collision.env_influence_distance);
    const double minimum = rows.d_min[index];
    const double influence = std::clamp(
        1.0 - (distance - minimum) / std::max(influence_distance - minimum, 1e-9),
        0.0, 1.0);
    policy_execution_guardrails_msgs::msg::ConstraintInfluence item;
    item.name = "row_" + std::to_string(index);
    item.constraint_type = identity.constraint_type;
    item.distance = distance;
    item.gradient_norm = rows.gradients.row(index).norm();
    item.witness_segment_length =
        (rows.robot_points.row(index) - rows.obstacle_points.row(index)).norm();
    item.row_age = rows.row_ages.size() == rows.distances.size()
                       ? rows.row_ages[index]
                       : 0;
    item.source_generation = rows.source_generation;
    item.esdf_vertex_key =
        identity.constraint_type == "esdf" ? rows.robot_indices[index] : -1;
    item.influence = influence;
    item.robot_point = RowPoint(rows.robot_points, index);
    item.obstacle_point = RowPoint(rows.obstacle_points, index);
    item.robot_link = identity.robot_link;
    item.obstacle_name = identity.obstacle_name;
    item.is_active = influence > 0.0;
    message.influences.push_back(std::move(item));
  }
  influence_publisher_->publish(std::move(message));
}

void IntelPegNode::PublishMarkers() {
  FclCollisionRows rows;
  std::vector<std::string> obstacle_names;
  SnapshotCollisionRows(&rows, &obstacle_names);
  const std::string &frame_id = params_.robot.base_frame;
  visualization_msgs::msg::MarkerArray message;
  const auto stamp = now();
  const int current_marker_count = rows.distances.size();
  for (int index = current_marker_count; index < last_marker_count_; ++index) {
    for (const char *name_space :
         {"constraint_lines", "robot_witness_points", "obstacle_witness_points"}) {
      message.markers.push_back(
          MakeMarker(frame_id, stamp, name_space, index, Marker::DELETE));
    }
  }
  for (int index = 0; index < last_marker_count_; ++index) {
    for (const int marker_id : {index, 100000 + index, 200000 + index}) {
      message.markers.push_back(MakeMarker(frame_id, stamp,
                                           "constraint_witnesses", marker_id,
                                           Marker::DELETE));
    }
  }
  for (int index = 0; index < rows.distances.size(); ++index) {
    CollisionRowIdentity identity;
    try {
      identity = intel_peg::DescribeCollisionRow(rows, index, source_links_,
                                                 obstacle_names);
    } catch (const std::exception &error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "Invalid collision marker identity: %s",
                            error.what());
      return;
    }
    const geometry_msgs::msg::Point robot_point =
        RowPoint(rows.robot_points, index);
    const geometry_msgs::msg::Point obstacle_point =
        RowPoint(rows.obstacle_points, index);
    Marker line =
        MakeMarker(frame_id, stamp, "constraint_lines", index, Marker::ADD);
    line.type = Marker::LINE_LIST;
    line.text = identity.robot_link + " -> " + identity.obstacle_name;
    line.scale.x = 0.004;
    line.color.r = 1.0;
    line.color.g = rows.distances[index] <= rows.d_min[index] ? 0.1 : 0.8;
    line.color.b = 0.1;
    line.color.a = 0.8;
    line.points = {robot_point, obstacle_point};
    message.markers.push_back(std::move(line));
    message.markers.push_back(MakeWitnessSphere(
        frame_id, stamp, "robot_witness_points", index, robot_point, true));
    message.markers.push_back(MakeWitnessSphere(
        frame_id, stamp, "obstacle_witness_points", index, obstacle_point,
        false));
  }
  last_marker_count_ = rows.distances.size();
  marker_publisher_->publish(std::move(message));
}

} // namespace policy_execution_guardrails
