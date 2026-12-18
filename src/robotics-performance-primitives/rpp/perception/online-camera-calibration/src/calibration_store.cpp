// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "online_camera_calibration/calibration_store.hpp"

#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <functional>
#include <stdexcept>

#include "online_camera_calibration/transform_math.hpp"

namespace online_camera_calibration
{
namespace
{

constexpr int kArtifactSchemaVersion = 1;
constexpr const char * kRevisionInfix = "_revision_";

std::optional<std::size_t> revision_number(
  const std::filesystem::path & path, const std::string & camera)
{
  const auto name = path.filename().string();
  const auto prefix = camera + kRevisionInfix;
  if (name.rfind(prefix, 0) != 0 || path.extension() != ".yaml") {
    return std::nullopt;
  }
  const auto digits = name.substr(prefix.size(), name.size() - prefix.size() - 5);
  if (digits.empty() || !std::all_of(digits.begin(), digits.end(), [](unsigned char c) {
        return std::isdigit(c);
      })) {
    return std::nullopt;
  }
  try {
    return static_cast<std::size_t>(std::stoull(digits));
  } catch (const std::out_of_range &) {
    return std::nullopt;
  }
}

Eigen::Isometry3d read_pose(const YAML::Node & document)
{
  const auto translation = document["translation_m"].as<std::vector<double>>();
  const auto quaternion = document["quaternion_xyzw"].as<std::vector<double>>();
  if (translation.size() != 3 || quaternion.size() != 4) {
    throw std::runtime_error("pose fields are incomplete");
  }
  const RigidTransform pose{
    Eigen::Vector3d(translation[0], translation[1], translation[2]),
    Eigen::Quaterniond(quaternion[3], quaternion[0], quaternion[1], quaternion[2])};
  return to_isometry(pose);
}

/// Writes the text and flushes it to the disk; removes the file and throws on any error.
void write_durably(const std::filesystem::path & path, const std::string & text)
{
  std::FILE * file = std::fopen(path.c_str(), "w");
  if (file == nullptr) {
    throw std::runtime_error("cannot create calibration file " + path.string());
  }
  const bool written = std::fwrite(text.data(), 1, text.size(), file) == text.size() &&
                       std::fflush(file) == 0 && ::fsync(::fileno(file)) == 0;
  const bool closed = std::fclose(file) == 0;
  if (!written || !closed) {
    std::filesystem::remove(path);
    throw std::runtime_error("cannot write calibration file " + path.string());
  }
}

}  // namespace

CalibrationStore::CalibrationStore(PersistenceConfig config, std::string base_frame_id)
: config_(std::move(config)), base_frame_id_(std::move(base_frame_id))
{
}

std::optional<StoredCalibration> CalibrationStore::load_latest(
  const CameraConfig & camera, const std::set<std::int64_t> & tag_ids,
  std::vector<std::string> & warnings)
{
  for (const auto & [number, path] : revisions(camera.name)) {
    try {
      auto stored = read(path, camera, tag_ids);
      stored.revision = number;
      history_[camera.name] = {number, stored.T_base_link};
      return stored;
    } catch (const std::exception & error) {
      warnings.push_back("ignored invalid calibration file " + path.string() + ": " + error.what());
    }
  }
  return std::nullopt;
}

std::optional<std::size_t> CalibrationStore::save(
  const CameraConfig & camera, std::int64_t tag_id, const Eigen::Isometry3d & T_base_link)
{
  auto & history = history_[camera.name];
  if (history.pose) {
    const auto difference = pose_difference(T_base_link, *history.pose);
    if (within(
          difference, config_.translation_change_threshold_m,
          config_.rotation_change_threshold_rad)) {
      return std::nullopt;
    }
  }
  const std::filesystem::path directory(config_.output_directory);
  std::filesystem::create_directories(directory);
  // Number after every file on disk, so the new revision is the newest even when
  // invalid revisions with higher numbers exist; pruning keeps the newest files.
  const auto stored = revisions(camera.name);
  const auto revision = std::max(history.revision, stored.empty() ? 0 : stored.front().first) + 1;
  const auto path = directory / (camera.name + kRevisionInfix + std::to_string(revision) + ".yaml");
  write(path, camera, tag_id, T_base_link);
  history = {revision, T_base_link};
  prune(camera.name);
  return revision;
}

std::size_t CalibrationStore::revision(const std::string & camera) const
{
  const auto entry = history_.find(camera);
  return entry == history_.end() ? 0 : entry->second.revision;
}

std::vector<std::pair<std::size_t, std::filesystem::path>> CalibrationStore::revisions(
  const std::string & camera) const
{
  std::vector<std::pair<std::size_t, std::filesystem::path>> result;
  const std::filesystem::path directory(config_.output_directory);
  if (!std::filesystem::is_directory(directory)) {
    return result;
  }
  for (const auto & entry : std::filesystem::directory_iterator(directory)) {
    const auto number = revision_number(entry.path(), camera);
    if (entry.is_regular_file() && number) {
      result.emplace_back(*number, entry.path());
    }
  }
  std::sort(result.begin(), result.end(), std::greater<>());
  return result;
}

StoredCalibration CalibrationStore::read(
  const std::filesystem::path & path, const CameraConfig & camera,
  const std::set<std::int64_t> & tag_ids) const
{
  const auto document = YAML::LoadFile(path.string());
  if (
    document["base_frame"].as<std::string>() != base_frame_id_ ||
    document["camera_frame"].as<std::string>() != camera.link_frame) {
    throw std::runtime_error("frames do not match the configuration");
  }
  StoredCalibration stored;
  stored.tag_id = document["accepted_tag_id"].as<std::int64_t>();
  if (tag_ids.count(stored.tag_id) == 0) {
    throw std::runtime_error("accepted tag is not configured");
  }
  stored.T_base_link = read_pose(document);
  return stored;
}

void CalibrationStore::write(
  const std::filesystem::path & path, const CameraConfig & camera, std::int64_t tag_id,
  const Eigen::Isometry3d & T_base_link) const
{
  const Eigen::Quaterniond rotation(T_base_link.linear());
  const auto & t = T_base_link.translation();
  YAML::Emitter out;
  out.SetDoublePrecision(12);
  out << YAML::BeginMap;
  out << YAML::Key << "schema_version" << YAML::Value << kArtifactSchemaVersion;
  out << YAML::Key << "camera" << YAML::Value << camera.name;
  out << YAML::Key << "base_frame" << YAML::Value << base_frame_id_;
  out << YAML::Key << "camera_frame" << YAML::Value << camera.link_frame;
  out << YAML::Key << "accepted_tag_id" << YAML::Value << tag_id;
  out << YAML::Key << "translation_m" << YAML::Value << YAML::Flow
      << std::vector<double>{t.x(), t.y(), t.z()};
  out << YAML::Key << "quaternion_xyzw" << YAML::Value << YAML::Flow
      << std::vector<double>{rotation.x(), rotation.y(), rotation.z(), rotation.w()};
  out << YAML::EndMap;
  auto partial = path;
  partial += ".partial";
  write_durably(partial, std::string(out.c_str()) + "\n");
  std::filesystem::rename(partial, path);
}

void CalibrationStore::prune(const std::string & camera) const
{
  const auto files = revisions(camera);
  for (std::size_t index = config_.history_limit; index < files.size(); ++index) {
    std::filesystem::remove(files[index].second);
  }
}

}  // namespace online_camera_calibration
