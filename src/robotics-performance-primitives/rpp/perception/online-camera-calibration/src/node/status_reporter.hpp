// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include "camera_pipeline.hpp"
#include "online_camera_calibration/configuration.hpp"

namespace online_camera_calibration
{

/// Diagnostic status of one camera: state, mode, metrics and fused tag statistics.
diagnostic_msgs::msg::DiagnosticStatus camera_diagnostics(
  const CameraPipeline & pipeline, const CalibrationConfig & config, bool processing_enabled,
  std::size_t persistence_revision);

}  // namespace online_camera_calibration
