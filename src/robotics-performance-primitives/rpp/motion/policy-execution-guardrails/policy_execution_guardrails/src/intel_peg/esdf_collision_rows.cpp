// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "policy_execution_guardrails/intel_peg/esdf_collision_rows.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <vector>

namespace policy_execution_guardrails::intel_peg {
namespace {

struct Row {
  double distance;
  Eigen::VectorXd gradient;
  int vertex_index;
  int link_index;
  Eigen::Vector3d point;
  Eigen::Vector3d obstacle_point;
  int source_link_index{-1};
};

FclCollisionRows PackRows(const std::vector<Row> &rows, int num_dof,
                          double min_distance, double cbf_alpha) {
  FclCollisionRows result;
  const int count = static_cast<int>(rows.size());
  result.distances = Eigen::VectorXd::Zero(count);
  result.gradients = Eigen::MatrixXd::Zero(count, num_dof);
  result.d_min = Eigen::VectorXd::Constant(count, min_distance);
  result.alpha = Eigen::VectorXd::Constant(count, cbf_alpha);
  result.robot_indices = Eigen::VectorXi::Zero(count);
  result.obstacle_indices = Eigen::VectorXi::Constant(count, -1);
  result.robot_link_indices = Eigen::VectorXi::Zero(count);
  result.obstacle_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.robot_source_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.obstacle_source_link_indices = Eigen::VectorXi::Constant(count, -1);
  // Keep the producer's row kind correct before controller cache/merge too.
  result.is_self_collision = Eigen::VectorXi::Constant(count, 2);
  result.row_ages = Eigen::VectorXi::Zero(count);
  result.robot_points = Eigen::MatrixXd::Zero(count, 3);
  result.obstacle_points = Eigen::MatrixXd::Zero(count, 3);
  for (int index = 0; index < count; ++index) {
    const Row &row = rows[index];
    result.distances[index] = row.distance;
    result.gradients.row(index) = row.gradient.transpose();
    result.robot_indices[index] = row.vertex_index;
    result.robot_link_indices[index] = row.link_index;
    result.robot_source_link_indices[index] = row.source_link_index;
    result.robot_points.row(index) = row.point.transpose();
    result.obstacle_points.row(index) = row.obstacle_point.transpose();
  }
  return result;
}

} // namespace

std::vector<std::size_t> SelectWitnessRows(const std::vector<int> &identities,
                                           const std::vector<bool> &priority,
                                           const int max_witnesses,
                                           const int priority_per_link) {
  const std::size_t count = identities.size();
  std::vector<std::size_t> selected;
  std::vector<std::size_t> rest;
  std::map<int, int> reserved;
  for (std::size_t index = 0; index < count; ++index) {
    if (priority[index] && reserved[identities[index]] < priority_per_link) {
      ++reserved[identities[index]];
      selected.push_back(index);
    } else {
      rest.push_back(index);
    }
  }
  for (const std::size_t index : rest) {
    selected.push_back(index);
  }
  std::sort(selected.begin(), selected.end());
  if (max_witnesses > 0 && selected.size() > static_cast<std::size_t>(max_witnesses)) {
    selected.resize(static_cast<std::size_t>(max_witnesses));
  }
  return selected;
}

FclCollisionRows ComputeEsdfCollisionRows(
    KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
  PrimitiveFclCollisionChecker &collision_checker,
  const DoubleBufferedEsdf &esdf_buffer, const double influence_distance,
  const double min_distance, const double cbf_alpha, const int max_witnesses,
  const int vertex_query_budget, const int lower_priority_offset,
  const int priority_witnesses_per_link) {
  // Validate assigned robot sources even if no field is available to query.
  (void)collision_checker.EnvironmentPairCount();
  const auto active = esdf_buffer.Acquire();
  if (!active) {
    return PackRows({}, chain.num_dof(), min_distance, cbf_alpha);
  }
  const tsdf_esdf::EsdfFieldQuery query(active->generation);
  const auto vertices = collision_checker.RobotCollisionMeshVertices(
      chain, q, vertex_query_budget, lower_priority_offset);
  std::vector<Row> rows;
  rows.reserve(vertices.size());
  for (int index = 0; index < static_cast<int>(vertices.size()); ++index) {
    const auto &vertex = vertices[index];
    const Eigen::Vector3d point_esdf =
        active->transform.pointToEsdf(vertex.world_point);
    const auto sample = query.query({static_cast<float>(point_esdf.x()),
                                     static_cast<float>(point_esdf.y()),
                                     static_cast<float>(point_esdf.z())});
    if (!sample.valid() || !std::isfinite(sample.distance_m)) {
      continue;
    }
    const double distance = static_cast<double>(sample.distance_m);
    if (distance >= influence_distance) {
      continue;
    }
    const Eigen::Vector3d gradient = active->transform.gradientToSolver(
        Eigen::Vector3d(sample.gradient_m_inv.x, sample.gradient_m_inv.y,
                        sample.gradient_m_inv.z));
    if (!gradient.allFinite() || gradient.squaredNorm() <= 1e-12) {
      continue;
    }
    const Eigen::MatrixXd jacobian =
      collision_checker.PositionJacobianForGeometry(
        chain, q, vertex.geometry_index, vertex.world_point);
    const Eigen::VectorXd row_gradient = jacobian.transpose() * gradient;
    const int vertex_key = vertex.geometry_index * 1000000 + vertex.vertex_index;
    rows.push_back(Row{distance, row_gradient, vertex_key, vertex.link_index,
                       vertex.world_point,
                       vertex.world_point - gradient * distance,
                       vertex.source_link_index});
  }
  std::sort(rows.begin(), rows.end(),
            [](const Row &left, const Row &right) {
              return left.distance < right.distance;
            });
  std::vector<int> identities;
  std::vector<bool> priority;
  identities.reserve(rows.size());
  priority.reserve(rows.size());
  for (const Row &row : rows) {
    const int identity = row.source_link_index >= 0 ? row.source_link_index : row.link_index;
    identities.push_back(identity);
    priority.push_back(collision_checker.IsEsdfPrioritySourceLink(identity));
  }
  std::vector<Row> kept;
  for (const std::size_t index :
       SelectWitnessRows(identities, priority, max_witnesses, priority_witnesses_per_link)) {
    kept.push_back(std::move(rows[index]));
  }
  rows = std::move(kept);
  FclCollisionRows result =
      PackRows(rows, chain.num_dof(), min_distance, cbf_alpha);
  result.source_generation = active->product_sequence;
  return result;
}

} // namespace policy_execution_guardrails::intel_peg