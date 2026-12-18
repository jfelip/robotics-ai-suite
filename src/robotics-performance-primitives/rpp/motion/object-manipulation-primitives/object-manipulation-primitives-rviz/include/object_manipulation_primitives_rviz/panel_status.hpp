// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef OBJECT_MANIPULATION_PRIMITIVES_RVIZ__PANEL_STATUS_HPP_
#define OBJECT_MANIPULATION_PRIMITIVES_RVIZ__PANEL_STATUS_HPP_

#include <QString>
#include <chrono>
#include <cstdint>

namespace object_manipulation_primitives_rviz
{

struct StatusDisplay
{
  QString text;
  QString tone;
  QString detail;
};

struct ModeDisplay
{
  StatusDisplay display;
  QString mode;
  bool transitioning{false};
  bool valid{false};
};

// Parse the JSON status of the mode orchestrator into a display and the active mode.
ModeDisplay parseModeStatus(const QString & json);

// Accessed only on the Qt thread, including completion and timeout handling.
// Generations cover both endpoint changes and retries of the same endpoint.
struct StatusRequest
{
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  uint64_t generation{0};
  int64_t request_id{0};
  bool pending{false};
  Time deadline{};
  Time next_poll{};

  bool ready(Time now) const { return !pending && now >= next_poll; }
  bool expired(Time now) const { return pending && now >= deadline; }
  bool accepts(uint64_t token, Time now) const
  {
    return pending && generation == token && now < deadline;
  }
  uint64_t begin(Time now, std::chrono::milliseconds interval)
  {
    pending = true;
    deadline = now + std::chrono::seconds(2);
    next_poll = now + interval;
    return ++generation;
  }
  void reset(Time next = Time{})
  {
    ++generation;
    pending = false;
    next_poll = next;
  }
};

}  // namespace object_manipulation_primitives_rviz

#endif  // OBJECT_MANIPULATION_PRIMITIVES_RVIZ__PANEL_STATUS_HPP_