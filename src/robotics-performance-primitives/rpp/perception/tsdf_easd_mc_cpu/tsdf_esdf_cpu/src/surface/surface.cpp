// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Geometry>
#include <cmath>
#include <tsdf_esdf/surface/surface.hpp>

namespace tsdf_esdf
{

void Surface::reserve(std::size_t triangle_capacity)
{
  const std::size_t vertex_capacity = triangle_capacity * 3u;
  vertices_.reserve(vertex_capacity);
  normals_.reserve(vertex_capacity);
  scalar_values_.reserve(vertex_capacity);
}

void Surface::clear()
{
  vertices_.clear();
  normals_.clear();
  scalar_values_.clear();
}

void Surface::addTriangle(
  const Eigen::Vector3f & a, const Eigen::Vector3f & b, const Eigen::Vector3f & c)
{
  const Eigen::Vector3f normal = (b - a).cross(c - a);
  const float length = normal.norm();
  if (!(length > 1e-7f) || !std::isfinite(length)) {
    return;
  }
  const Eigen::Vector3f unit_normal = normal / length;
  addTriangle(a, b, c, unit_normal, unit_normal, unit_normal);
}

void Surface::addTriangle(
  const Eigen::Vector3f & a, const Eigen::Vector3f & b, const Eigen::Vector3f & c,
  const Eigen::Vector3f & normal_a, const Eigen::Vector3f & normal_b,
  const Eigen::Vector3f & normal_c)
{
  const float normal_a_length = normal_a.norm();
  const float normal_b_length = normal_b.norm();
  const float normal_c_length = normal_c.norm();
  if (
    !a.allFinite() || !b.allFinite() || !c.allFinite() || !(normal_a_length > 1e-7f) ||
    !(normal_b_length > 1e-7f) || !(normal_c_length > 1e-7f) || !std::isfinite(normal_a_length) ||
    !std::isfinite(normal_b_length) || !std::isfinite(normal_c_length)) {
    return;
  }
  vertices_.push_back(a);
  vertices_.push_back(b);
  vertices_.push_back(c);
  normals_.push_back(normal_a / normal_a_length);
  normals_.push_back(normal_b / normal_b_length);
  normals_.push_back(normal_c / normal_c_length);
  scalar_values_.push_back(0.0f);
  scalar_values_.push_back(0.0f);
  scalar_values_.push_back(0.0f);
}

}  // namespace tsdf_esdf
