// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <ostream>
#include <sstream>
#include <string>
#include <utility>

#include "intel_peg_node.hpp"

namespace policy_execution_guardrails {
namespace {

constexpr const char *kTraceDirectory = "/tmp/policy-execution-guardrails";

void WriteVector(std::ostream &stream, const Eigen::VectorXd &values) {
  for (int index = 0; index < values.size(); ++index) {
    if (index > 0) {
      stream << ';';
    }
    stream << std::setprecision(17) << values[index];
  }
}

} // namespace

// Creates the trace directory and returns a timestamped CSV path inside it.
std::string IntelPegNode::MakeTracePath() {
  std::filesystem::create_directories(kTraceDirectory);
  const std::time_t now_time =
      std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm local_time{};
  localtime_r(&now_time, &local_time);
  std::ostringstream path;
  path << kTraceDirectory << '/' << std::put_time(&local_time, "%Y%m%d_%H%M%S")
       << "_trajectory.csv";
  return path.str();
}

void IntelPegNode::TraceLoop() {
  std::ofstream output(trace_path_);
  if (!output) {
    RCLCPP_ERROR(get_logger(), "Unable to open PEG trace: %s",
                 trace_path_.c_str());
    return;
  }
  output << "timestamp_sec,configured_input_mode,active_source,"
            "source_generation,q,q_dot,requested_joint_velocity,twist,"
            "nominal_velocity,velocity\n";
  while (true) {
    TraceSample sample;
    {
      std::unique_lock<std::mutex> lock(trace_mutex_);
      trace_condition_.wait(lock, [this] {
        return stop_trace_thread_ || !trace_queue_.empty();
      });
      if (trace_queue_.empty() && stop_trace_thread_) {
        break;
      }
      sample = std::move(trace_queue_.front());
      trace_queue_.pop_front();
    }
    output << sample.timestamp_sec << ',' << sample.configured_input_mode
           << ',' << sample.active_source << ',' << sample.source_generation
           << ',';
    WriteVector(output, sample.q);
    output << ',';
    WriteVector(output, sample.q_dot);
    output << ',';
    WriteVector(output, sample.requested_joint_velocity);
    output << ',';
    WriteVector(output, sample.twist);
    output << ',';
    WriteVector(output, sample.nominal_velocity);
    output << ',';
    WriteVector(output, sample.velocity);
    output << '\n';
  }
  output.flush();
}

// Never blocks the control thread: samples are dropped when the queue is busy
// or full.
void IntelPegNode::EnqueueTrace(const ControlTick &tick,
                                const Eigen::VectorXd &nominal_velocity,
                                const Eigen::VectorXd &velocity) {
  if (!params_.trace.enabled) {
    return;
  }
  TraceSample sample;
  sample.timestamp_sec = std::chrono::duration<double>(
                             std::chrono::system_clock::now().time_since_epoch())
                             .count();
  sample.configured_input_mode = InputModeName(params_.control.input_mode);
  sample.active_source = CommandSourceName(tick.active_source);
  sample.source_generation = tick.source_generation;
  sample.q = tick.q;
  sample.q_dot = tick.q_dot;
  sample.requested_joint_velocity = tick.joint_velocity;
  sample.twist = tick.twist;
  sample.nominal_velocity = nominal_velocity;
  sample.velocity = velocity;
  std::unique_lock<std::mutex> lock(trace_mutex_, std::try_to_lock);
  if (!lock.owns_lock() ||
      trace_queue_.size() >=
          static_cast<std::size_t>(params_.trace.queue_capacity)) {
    return;
  }
  trace_queue_.push_back(std::move(sample));
  trace_condition_.notify_one();
}

} // namespace policy_execution_guardrails
