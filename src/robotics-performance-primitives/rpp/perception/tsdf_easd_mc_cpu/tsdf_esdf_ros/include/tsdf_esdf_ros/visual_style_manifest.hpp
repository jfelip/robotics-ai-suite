// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <yaml-cpp/yaml.h>

#include <cstdint>
#include <stdexcept>
#include <string>

namespace tsdf_esdf_ros
{

enum class MarkerStyle
{
  Cubes,
  Wireframe,
  Points
};

struct VisualStyle
{
  MarkerStyle marker_style{MarkerStyle::Cubes};
  std::uint8_t r{255};
  std::uint8_t g{255};
  std::uint8_t b{255};
  std::uint8_t a{255};
  double line_width_m{0.0025};
  double scale{1.0};
  bool enabled{true};
};

struct VisualStyleManifest
{
  VisualStyle grid_bounds;
  VisualStyle near_surface;
  VisualStyle occupied;
  VisualStyle non_empty;
  VisualStyle robot_mask;
  VisualStyle free_corridor;
  VisualStyle observed;

  static VisualStyleManifest defaults()
  {
    VisualStyleManifest manifest;
    manifest.grid_bounds = {MarkerStyle::Wireframe, 26, 166, 242, 140, 0.0025, 1.0, true};
    manifest.near_surface = {MarkerStyle::Cubes, 255, 235, 0, 173, 0.0025, 1.0, true};
    manifest.occupied = {MarkerStyle::Cubes, 230, 0, 204, 173, 0.0025, 1.0, true};
    manifest.non_empty = {MarkerStyle::Cubes, 26, 110, 242, 96, 0.0025, 1.0, true};
    manifest.robot_mask = {MarkerStyle::Cubes, 230, 0, 204, 115, 0.0025, 0.9, true};
    manifest.free_corridor = {MarkerStyle::Wireframe, 26, 217, 64, 20, 0.00075, 1.0, true};
    manifest.observed = {MarkerStyle::Points, 255, 26, 13, 255, 0.0025, 1.0, false};
    return manifest;
  }

  static VisualStyle load(const YAML::Node & node, VisualStyle value)
  {
    if (!node) return value;
    const auto style = node["style"] ? node["style"].as<std::string>() : "cubes";
    if (style == "cubes")
      value.marker_style = MarkerStyle::Cubes;
    else if (style == "wireframe")
      value.marker_style = MarkerStyle::Wireframe;
    else if (style == "points")
      value.marker_style = MarkerStyle::Points;
    else
      throw std::invalid_argument("visual manifest: unknown marker style " + style);
    if (node["rgb"]) {
      const auto rgb = node["rgb"];
      value.r = rgb[0].as<std::uint8_t>();
      value.g = rgb[1].as<std::uint8_t>();
      value.b = rgb[2].as<std::uint8_t>();
    }
    if (node["alpha"]) value.a = node["alpha"].as<std::uint8_t>();
    if (node["line_width_m"]) value.line_width_m = node["line_width_m"].as<double>();
    if (node["scale"]) value.scale = node["scale"].as<double>();
    if (node["enabled"]) value.enabled = node["enabled"].as<bool>();
    return value;
  }

  static VisualStyleManifest fromFile(const std::string & path)
  {
    VisualStyleManifest result = defaults();
    if (path.empty()) return result;
    const YAML::Node root = YAML::LoadFile(path);
    result.grid_bounds = load(root["layers"]["grid_bounds"], result.grid_bounds);
    result.near_surface = load(root["layers"]["near_surface"], result.near_surface);
    result.occupied = load(root["layers"]["occupied"], result.occupied);
    result.non_empty = load(root["layers"]["non_empty"], result.non_empty);
    result.robot_mask = load(root["layers"]["robot_mask"], result.robot_mask);
    result.free_corridor = load(root["layers"]["free_corridor"], result.free_corridor);
    result.observed = load(root["layers"]["observed"], result.observed);
    return result;
  }
};

}  // namespace tsdf_esdf_ros
