// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_SURFACE_SURFACE_HPP
#define TSDF_ESDF_SURFACE_SURFACE_HPP

#include <Eigen/Core>
#include <cstddef>
#include <vector>

namespace tsdf_esdf
{

class Surface
{
public:
  // Vertices and normals are expressed in the TSDF grid frame. Each group of
  // three vertices is one independently stored triangle; winding is the
  // extractor's outward-facing convention. Consumers must use the product
  // grid frame and metadata rather than assuming a world frame.
  std::size_t vertexCount() const { return vertices_.size(); }
  std::size_t triangleCount() const { return vertices_.size() / 3u; }
  void reserve(std::size_t triangle_capacity);
  const std::vector<Eigen::Vector3f> & vertices() const { return vertices_; }
  const std::vector<Eigen::Vector3f> & normals() const { return normals_; }
  const std::vector<float> & scalarValues() const { return scalar_values_; }

  void clear();
  void addTriangle(const Eigen::Vector3f & a, const Eigen::Vector3f & b, const Eigen::Vector3f & c);
  void addTriangle(
    const Eigen::Vector3f & a, const Eigen::Vector3f & b, const Eigen::Vector3f & c,
    const Eigen::Vector3f & normal_a, const Eigen::Vector3f & normal_b,
    const Eigen::Vector3f & normal_c);

private:
  std::vector<Eigen::Vector3f> vertices_;
  std::vector<Eigen::Vector3f> normals_;
  std::vector<float> scalar_values_;
};

}  // namespace tsdf_esdf

#endif
