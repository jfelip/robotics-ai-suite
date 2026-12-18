// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "online_camera_calibration/configuration.hpp"

namespace online_camera_calibration
{

struct StoredCalibration
{
  std::size_t revision{0};
  std::int64_t tag_id{0};
  Eigen::Isometry3d T_base_link{Eigen::Isometry3d::Identity()};
};

/// Accepted calibrations on disk: one atomically written YAML file per revision
/// (<camera>_revision_<n>.yaml), with a bounded history per camera.
class CalibrationStore
{
public:
  CalibrationStore(PersistenceConfig config, std::string base_frame_id);

  /// Newest revision of the camera that matches the configured frames and tags.
  /// Invalid files are skipped and described in `warnings`.
  std::optional<StoredCalibration> load_latest(
    const CameraConfig & camera, const std::set<std::int64_t> & tag_ids,
    std::vector<std::string> & warnings);

  /// Writes a new revision when the pose moved by at least a change threshold
  /// since the last stored one. Returns the revision written, if any.
  std::optional<std::size_t> save(
    const CameraConfig & camera, std::int64_t tag_id, const Eigen::Isometry3d & T_base_link);

  /// Revision last loaded or written for the camera; 0 when none.
  std::size_t revision(const std::string & camera) const;

private:
  struct History
  {
    std::size_t revision{0};
    std::optional<Eigen::Isometry3d> pose;
  };

  std::vector<std::pair<std::size_t, std::filesystem::path>> revisions(
    const std::string & camera) const;
  StoredCalibration read(
    const std::filesystem::path & path, const CameraConfig & camera,
    const std::set<std::int64_t> & tag_ids) const;
  void write(
    const std::filesystem::path & path, const CameraConfig & camera, std::int64_t tag_id,
    const Eigen::Isometry3d & T_base_link) const;
  void prune(const std::string & camera) const;

  PersistenceConfig config_;
  std::string base_frame_id_;
  std::map<std::string, History> history_;
};

}  // namespace online_camera_calibration
