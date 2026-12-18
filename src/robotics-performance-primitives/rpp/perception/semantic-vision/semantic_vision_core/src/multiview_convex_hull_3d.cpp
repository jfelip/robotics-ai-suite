// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/multiview_convex_hull_3d.h"

#include <libqhull_r/qhull_ra.h>

#include <cmath>
#include <utility>
#include <vector>

namespace semantic_vision
{
namespace
{

bool finite(const cv::Vec3d & value)
{
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}

std::vector<cv::Vec3d> hull_vertices(const std::vector<ConvexHullTriangle3d> & triangles)
{
  std::vector<cv::Vec3d> vertices;
  for (const ConvexHullTriangle3d & triangle : triangles) {
    for (const cv::Vec3d & candidate : triangle) {
      bool duplicate = false;
      for (const cv::Vec3d & existing : vertices) {
        if (cv::norm(candidate - existing) <= 1.0e-12) {
          duplicate = true;
          break;
        }
      }
      if (!duplicate) {
        vertices.push_back(candidate);
      }
    }
  }
  return vertices;
}

cv::Vec3d support_point(const std::vector<cv::Vec3d> & vertices, const cv::Vec3d & direction)
{
  cv::Vec3d support = vertices.front();
  double maximum_projection = support.dot(direction);
  for (std::size_t index = 1U; index < vertices.size(); ++index) {
    const double projection = vertices[index].dot(direction);
    if (projection > maximum_projection) {
      maximum_projection = projection;
      support = vertices[index];
    }
  }
  return support;
}

cv::Vec3d minkowski_support(
  const std::vector<cv::Vec3d> & first, const std::vector<cv::Vec3d> & second,
  const cv::Vec3d & direction)
{
  return support_point(first, direction) - support_point(second, -direction);
}

bool update_line(std::vector<cv::Vec3d> & simplex, cv::Vec3d & direction, double tolerance_m)
{
  const cv::Vec3d a = simplex.back();
  const cv::Vec3d b = simplex[simplex.size() - 2U];
  const cv::Vec3d ao = -a;
  const cv::Vec3d ab = b - a;
  if (cv::norm(ao) <= tolerance_m) {
    return true;
  }
  if (ab.dot(ao) <= 0.0) {
    simplex = {a};
    direction = ao;
    return false;
  }
  direction = ab.cross(ao).cross(ab);
  return cv::norm(direction) <= tolerance_m;
}

bool update_triangle(std::vector<cv::Vec3d> & simplex, cv::Vec3d & direction, double tolerance_m)
{
  const cv::Vec3d a = simplex.back();
  const cv::Vec3d b = simplex[simplex.size() - 2U];
  const cv::Vec3d c = simplex[simplex.size() - 3U];
  const cv::Vec3d ao = -a;
  const cv::Vec3d ab = b - a;
  const cv::Vec3d ac = c - a;
  const cv::Vec3d abc = ab.cross(ac);

  if (abc.cross(ac).dot(ao) > 0.0) {
    if (ac.dot(ao) > 0.0) {
      simplex = {c, a};
      direction = ac.cross(ao).cross(ac);
      return cv::norm(direction) <= tolerance_m;
    }
    simplex = {b, a};
    return update_line(simplex, direction, tolerance_m);
  }
  if (ab.cross(abc).dot(ao) > 0.0) {
    simplex = {b, a};
    return update_line(simplex, direction, tolerance_m);
  }
  if (abc.dot(ao) > 0.0) {
    direction = abc;
  } else {
    simplex = {b, c, a};
    direction = -abc;
  }
  return cv::norm(direction) <= tolerance_m;
}

bool origin_outside_face(
  const cv::Vec3d & a, const cv::Vec3d & b, const cv::Vec3d & c, const cv::Vec3d & opposite,
  double tolerance_m, std::vector<cv::Vec3d> & simplex, cv::Vec3d & direction)
{
  cv::Vec3d normal = (b - a).cross(c - a);
  cv::Vec3d first = b;
  cv::Vec3d second = c;
  if (normal.dot(opposite - a) > 0.0) {
    normal = -normal;
    std::swap(first, second);
  }
  const double normal_norm = cv::norm(normal);
  if (normal_norm <= tolerance_m || normal.dot(-a) <= tolerance_m * normal_norm) {
    return false;
  }
  simplex = {second, first, a};
  direction = normal;
  return true;
}

bool update_tetrahedron(std::vector<cv::Vec3d> & simplex, cv::Vec3d & direction, double tolerance_m)
{
  const cv::Vec3d a = simplex.back();
  const cv::Vec3d b = simplex[simplex.size() - 2U];
  const cv::Vec3d c = simplex[simplex.size() - 3U];
  const cv::Vec3d d = simplex[simplex.size() - 4U];
  if (origin_outside_face(a, b, c, d, tolerance_m, simplex, direction)) {
    return false;
  }
  if (origin_outside_face(a, c, d, b, tolerance_m, simplex, direction)) {
    return false;
  }
  if (origin_outside_face(a, d, b, c, tolerance_m, simplex, direction)) {
    return false;
  }
  return true;
}

bool update_simplex(std::vector<cv::Vec3d> & simplex, cv::Vec3d & direction, double tolerance_m)
{
  if (simplex.size() == 2U) {
    return update_line(simplex, direction, tolerance_m);
  }
  if (simplex.size() == 3U) {
    return update_triangle(simplex, direction, tolerance_m);
  }
  return update_tetrahedron(simplex, direction, tolerance_m);
}

}  // namespace

Status build_convex_hull_3d(
  const BaseFrameSemanticSurflet & surflet, std::vector<ConvexHullTriangle3d> & triangles)
{
  triangles.clear();
  if (surflet.accepted_points.size() < 4U) {
    return Status::error(
      StatusCode::kInvalidArgument, "3D convex hull requires at least four points");
  }

  std::vector<double> coordinates;
  coordinates.reserve(3U * surflet.accepted_points.size());
  for (const SurfletPointSample & sample : surflet.accepted_points) {
    if (!finite(sample.position)) {
      return Status::error(StatusCode::kInvalidArgument, "3D convex hull points must be finite");
    }
    coordinates.push_back(sample.position[0]);
    coordinates.push_back(sample.position[1]);
    coordinates.push_back(sample.position[2]);
  }

  QHULL_LIB_CHECK
  qhT qh_storage;
  qhT * qh = &qh_storage;
  qh_zero(qh, stderr);
  char options[] = "qhull QJ Pp";
  const int exit_code = qh_new_qhull(
    qh, 3, static_cast<int>(surflet.accepted_points.size()), coordinates.data(), 0, options,
    nullptr, stderr);
  if (exit_code != qh_ERRnone) {
    qh_freeqhull(qh, !qh_ALL);
    int remaining_long_allocations = 0;
    int remaining_long_bytes = 0;
    qh_memfreeshort(qh, &remaining_long_allocations, &remaining_long_bytes);
    return Status::error(StatusCode::kInternalError, "Qhull failed to construct a 3D hull");
  }

  facetT * facet = nullptr;
  FORALLfacets
  {
    if (!facet->good || !facet->simplicial) {
      continue;
    }
    ConvexHullTriangle3d triangle;
    std::size_t vertex_index = 0U;
    vertexT * vertex = nullptr;
    vertexT ** vertexp = nullptr;
    FOREACHvertex_(facet->vertices)
    {
      if (vertex_index < triangle.size()) {
        triangle[vertex_index] = cv::Vec3d(vertex->point[0], vertex->point[1], vertex->point[2]);
      }
      ++vertex_index;
    }
    if (vertex_index == triangle.size()) {
      const cv::Vec3d rendered_normal =
        (triangle[1] - triangle[0]).cross(triangle[2] - triangle[0]);
      const cv::Vec3d qhull_normal(facet->normal[0], facet->normal[1], facet->normal[2]);
      if (rendered_normal.dot(qhull_normal) < 0.0) {
        std::swap(triangle[1], triangle[2]);
      }
      triangles.push_back(triangle);
    }
  }

  qh_freeqhull(qh, !qh_ALL);
  int remaining_long_allocations = 0;
  int remaining_long_bytes = 0;
  qh_memfreeshort(qh, &remaining_long_allocations, &remaining_long_bytes);
  if (triangles.empty()) {
    return Status::error(StatusCode::kInternalError, "Qhull returned no triangular facets");
  }
  return Status::ok();
}

bool convex_hulls_intersect(
  const std::vector<ConvexHullTriangle3d> & first, const std::vector<ConvexHullTriangle3d> & second,
  double tolerance_m)
{
  if (first.empty() || second.empty() || !std::isfinite(tolerance_m) || tolerance_m < 0.0) {
    return false;
  }
  const std::vector<cv::Vec3d> first_vertices = hull_vertices(first);
  const std::vector<cv::Vec3d> second_vertices = hull_vertices(second);
  if (first_vertices.empty() || second_vertices.empty()) {
    return false;
  }

  cv::Vec3d first_center(0.0, 0.0, 0.0);
  for (const cv::Vec3d & vertex : first_vertices) {
    first_center += vertex;
  }
  first_center *= 1.0 / static_cast<double>(first_vertices.size());
  cv::Vec3d second_center(0.0, 0.0, 0.0);
  for (const cv::Vec3d & vertex : second_vertices) {
    second_center += vertex;
  }
  second_center *= 1.0 / static_cast<double>(second_vertices.size());

  cv::Vec3d direction = first_center - second_center;
  if (cv::norm(direction) <= tolerance_m) {
    direction = cv::Vec3d(1.0, 0.0, 0.0);
  }
  std::vector<cv::Vec3d> simplex;
  simplex.push_back(minkowski_support(first_vertices, second_vertices, direction));
  direction = -simplex.back();
  if (cv::norm(direction) <= tolerance_m) {
    return true;
  }

  for (int iteration = 0; iteration < 64; ++iteration) {
    const cv::Vec3d support = minkowski_support(first_vertices, second_vertices, direction);
    const double direction_norm = cv::norm(direction);
    if (direction_norm <= tolerance_m) {
      return true;
    }
    if (support.dot(direction) < -tolerance_m * direction_norm) {
      return false;
    }
    bool duplicate = false;
    for (const cv::Vec3d & existing : simplex) {
      if (cv::norm(support - existing) <= 1.0e-12) {
        duplicate = true;
        break;
      }
    }
    if (duplicate) {
      return support.dot(direction) <= tolerance_m * direction_norm;
    }
    simplex.push_back(support);
    if (update_simplex(simplex, direction, tolerance_m)) {
      return true;
    }
  }
  return false;
}

}  // namespace semantic_vision
