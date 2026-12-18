// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "policy_execution_guardrails/intel_peg/fcl_collision_rows.hpp"

#include <Eigen/Geometry>

#include <fcl/fcl.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace policy_execution_guardrails::intel_peg {
namespace {

constexpr double kAttachmentUpdateTolerance = 1e-4;

struct RowScratch {
  double distance{0.0};
  Eigen::VectorXd gradient;
  double d_min{0.0};
  double alpha{1.0};
  int robot_index{-1};
  int obstacle_index{-1};
  int robot_link_index{-1};
  int obstacle_link_index{-1};
  int robot_source_link_index{-1};
  int obstacle_source_link_index{-1};
  int is_self_collision{0};
  Eigen::Vector3d robot_point{Eigen::Vector3d::Zero()};
  Eigen::Vector3d obstacle_point{Eigen::Vector3d::Zero()};
};

void ThrowInvalidDimensions(const char *message) {
  throw std::invalid_argument(message);
}

Eigen::Matrix4d TransformFromRows(const Eigen::MatrixXd &rows,
                                  const int row_index) {
  Eigen::Matrix4d transform;
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      transform(row, col) = rows(row_index, 4 * row + col);
    }
  }
  return transform;
}

fcl::Transform3d ToFclTransform(const Eigen::Matrix4d &transform) {
  fcl::Transform3d fcl_transform = fcl::Transform3d::Identity();
  fcl_transform.linear() = transform.block<3, 3>(0, 0);
  fcl_transform.translation() = transform.block<3, 1>(0, 3);
  return fcl_transform;
}

Eigen::Matrix4d
PoseXyzwToMatrix(const Eigen::Ref<const Eigen::VectorXd> &pose) {
  if (pose.size() != 7) {
    ThrowInvalidDimensions("pose must have shape (7,)");
  }
  Eigen::Quaterniond quat(pose[6], pose[3], pose[4], pose[5]);
  if (quat.norm() < 1e-12) {
    quat = Eigen::Quaterniond::Identity();
  } else {
    quat.normalize();
  }
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = quat.toRotationMatrix();
  transform.block<3, 1>(0, 3) = pose.head<3>();
  return transform;
}

Eigen::Vector3d NormalFromWitnessPoints(const Eigen::Vector3d &robot_point,
                                        const Eigen::Vector3d &obstacle_point) {
  const Eigen::Vector3d diff = robot_point - obstacle_point;
  const double norm = diff.norm();
  if (norm < 1e-12) {
    return Eigen::Vector3d(1.0, 0.0, 0.0);
  }
  return diff / norm;
}

Eigen::Vector3d NormalFromOverlapCenters(const Eigen::Vector3d &robot_center,
                                         const Eigen::Vector3d &obstacle_center,
                                         const Eigen::Vector3d &fallback) {
  const Eigen::Vector3d diff = robot_center - obstacle_center;
  const double norm = diff.norm();
  if (norm < 1e-12) {
    return fallback;
  }
  return diff / norm;
}

void ResolveWitnessPoints(const fcl::DistanceResultd &result,
                          const fcl::CollisionObjectd &robot_object,
                          const fcl::CollisionObjectd &other_object,
                          Eigen::Vector3d *robot_point,
                          Eigen::Vector3d *other_point) {
  const auto *robot_geometry = robot_object.collisionGeometry().get();
  const auto *other_geometry = other_object.collisionGeometry().get();
  // FCL may reorder primitive/BVH queries; witnesses follow result.o1/o2.
  if (result.o1 == robot_geometry && result.o2 == other_geometry) {
    *robot_point = result.nearest_points[0];
    *other_point = result.nearest_points[1];
  } else if (result.o1 == other_geometry && result.o2 == robot_geometry) {
    *robot_point = result.nearest_points[1];
    *other_point = result.nearest_points[0];
  } else {
    throw std::runtime_error(
        "FCL distance result geometry identities do not match queried objects");
  }
  const double sep = (*robot_point - *other_point).norm();
  if (sep > 1e-9) {
    return;
  }

  const Eigen::Vector3d robot_center = robot_object.getTranslation();
  const Eigen::Vector3d other_center = other_object.getTranslation();
  const Eigen::Vector3d normal =
      NormalFromWitnessPoints(robot_center, other_center);
  const double half_depth = 0.5 * std::abs(result.min_distance);
  *robot_point = robot_center - half_depth * normal;
  *other_point = other_center + half_depth * normal;
}

struct DistanceRequests {
  fcl::DistanceRequestd signed_request;
  fcl::DistanceRequestd unsigned_request;
};

DistanceRequests MakeDistanceRequests() {
  DistanceRequests requests;
  requests.signed_request.enable_nearest_points = true;
  requests.signed_request.enable_signed_distance = true;
  requests.unsigned_request = requests.signed_request;
  requests.unsigned_request.enable_signed_distance = false;
  return requests;
}

bool ObjectsCollide(const fcl::CollisionObjectd &object_a,
                    const fcl::CollisionObjectd &object_b) {
  fcl::CollisionRequestd collision_request;
  collision_request.num_max_contacts = 1;
  collision_request.enable_contact = true;
  fcl::CollisionResultd collision_result;
  return fcl::collide(&object_a, &object_b, collision_request,
                      collision_result) > 0;
}

struct PairWitness {
  double distance{0.0};
  Eigen::Vector3d point_a;
  Eigen::Vector3d point_b;
  Eigen::Vector3d normal;
};

// Exact distance, witnesses and a-from-b normal of two posed objects. Only
// primitive pairs support signed distance; mesh pairs detect overlap with a
// collision query. Returns false when the pair is outside the influence band.
bool QueryPairWitness(const fcl::CollisionObjectd &object_a,
                      const Eigen::Vector3d &center_a,
                      const fcl::CollisionObjectd &object_b,
                      const Eigen::Vector3d &center_b,
                      const DistanceRequests &requests,
                      const double influence_distance, PairWitness *witness) {
  fcl::DistanceResultd distance_result;
  const bool supports_signed_distance =
      object_a.getObjectType() == fcl::OT_GEOM &&
      object_b.getObjectType() == fcl::OT_GEOM;
  const auto &request = supports_signed_distance ? requests.signed_request
                                                 : requests.unsigned_request;
  const double raw_distance =
      fcl::distance(&object_a, &object_b, request, distance_result);
  double distance = std::isfinite(distance_result.min_distance)
                        ? distance_result.min_distance
                        : raw_distance;
  const bool overlapping = supports_signed_distance
                               ? distance < 0.0
                               : ObjectsCollide(object_a, object_b);
  const bool unsupported_overlap = !supports_signed_distance && distance < 0.0;
  if (overlapping || unsupported_overlap) {
    distance = 0.0;
  }
  if (distance >= influence_distance) {
    return false;
  }
  witness->distance = distance;
  if (overlapping) {
    witness->point_a = center_a;
    witness->point_b = center_b;
    witness->normal = NormalFromOverlapCenters(
        center_a, center_b,
        NormalFromWitnessPoints(witness->point_a, witness->point_b));
    return true;
  }
  if (unsupported_overlap) {
    witness->point_a = object_a.getTranslation();
    witness->point_b = object_b.getTranslation();
  } else {
    ResolveWitnessPoints(distance_result, object_a, object_b,
                         &witness->point_a, &witness->point_b);
  }
  witness->normal = NormalFromWitnessPoints(witness->point_a, witness->point_b);
  return true;
}

using BestRowsBySourcePair = std::map<std::pair<int, int>, RowScratch>;

// Schedule order breaks distance ties by ordered geometry indices, matching
// the controller's geometry-keyed cache traversal.
void KeepClosestRowPerSourcePair(RowScratch &&row,
                                 BestRowsBySourcePair *best_rows) {
  const int identity_a = row.robot_source_link_index >= 0
                             ? row.robot_source_link_index
                             : row.robot_link_index;
  const int identity_b = row.obstacle_source_link_index >= 0
                             ? row.obstacle_source_link_index
                             : row.obstacle_link_index;
  const auto key = std::minmax(identity_a, identity_b);
  auto it = best_rows->find(key);
  if (it == best_rows->end() || row.distance < it->second.distance) {
    (*best_rows)[key] = std::move(row);
  }
}

FclCollisionRows PackRows(const std::vector<RowScratch> &rows,
                          const int num_dof, const int env_candidate_pairs,
                          const int env_exact_queries,
                          const int self_candidate_pairs,
                          const int self_exact_queries) {
  FclCollisionRows result;
  const int count = static_cast<int>(rows.size());
  result.distances = Eigen::VectorXd::Zero(count);
  result.gradients = Eigen::MatrixXd::Zero(count, num_dof);
  result.d_min = Eigen::VectorXd::Zero(count);
  result.alpha = Eigen::VectorXd::Zero(count);
  result.robot_indices = Eigen::VectorXi::Zero(count);
  result.obstacle_indices = Eigen::VectorXi::Zero(count);
  result.robot_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.obstacle_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.robot_source_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.obstacle_source_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.is_self_collision = Eigen::VectorXi::Zero(count);
  result.row_ages = Eigen::VectorXi::Zero(count);
  result.robot_points = Eigen::MatrixXd::Zero(count, 3);
  result.obstacle_points = Eigen::MatrixXd::Zero(count, 3);
  result.env_candidate_pairs = env_candidate_pairs;
  result.env_exact_queries = env_exact_queries;
  result.self_candidate_pairs = self_candidate_pairs;
  result.self_exact_queries = self_exact_queries;
  for (int row = 0; row < count; ++row) {
    result.distances[row] = rows[row].distance;
    result.gradients.row(row) = rows[row].gradient.transpose();
    result.d_min[row] = rows[row].d_min;
    result.alpha[row] = rows[row].alpha;
    result.robot_indices[row] = rows[row].robot_index;
    result.obstacle_indices[row] = rows[row].obstacle_index;
    result.robot_link_indices[row] = rows[row].robot_link_index;
    result.obstacle_link_indices[row] = rows[row].obstacle_link_index;
    result.robot_source_link_indices[row] = rows[row].robot_source_link_index;
    result.obstacle_source_link_indices[row] =
      rows[row].obstacle_source_link_index;
    result.is_self_collision[row] = rows[row].is_self_collision;
    result.robot_points.row(row) = rows[row].robot_point.transpose();
    result.obstacle_points.row(row) = rows[row].obstacle_point.transpose();
  }
  return result;
}

// Unique nonempty names, in-range non-self parents, nonnegative rigid groups
// and exactly one root.
void ValidateSourceLinkEntries(const std::vector<CollisionSourceLink> &links) {
  const int count = static_cast<int>(links.size());
  std::set<std::string> names;
  int roots = 0;
  for (int index = 0; index < count; ++index) {
    const auto &link = links[index];
    if (link.name.empty() || !names.insert(link.name).second) {
      throw std::invalid_argument("source link names must be nonempty and unique");
    }
    if (link.parent_index < -1 || link.parent_index >= count ||
        link.parent_index == index) {
      throw std::invalid_argument("source link parent index is invalid");
    }
    if (link.rigid_group < 0) {
      throw std::invalid_argument("source link rigid group must be nonnegative");
    }
    roots += link.parent_index == -1 ? 1 : 0;
  }
  if (roots != 1) {
    throw std::invalid_argument("source links must have exactly one root");
  }
}

// Iterative traversal also supports deep source trees without recursion.
void ValidateSourceLinksAcyclic(const std::vector<CollisionSourceLink> &links) {
  const int count = static_cast<int>(links.size());
  std::vector<int> state(links.size(), 0);
  for (int index = 0; index < count; ++index) {
    int current = index;
    while (current != -1 && state[current] == 0) {
      state[current] = 1;
      current = links[current].parent_index;
    }
    if (current != -1 && state[current] == 1) {
      throw std::invalid_argument("source link parents contain a cycle");
    }
    current = index;
    while (current != -1 && state[current] == 1) {
      state[current] = 2;
      current = links[current].parent_index;
    }
  }
}

// A rigid group must be one connected component of the source tree; reuse
// across disconnected branches would silently suppress unrelated pairs.
void ValidateRigidGroupsConnected(
    const std::vector<CollisionSourceLink> &links) {
  std::set<int> group_roots;
  for (const auto &link : links) {
    if ((link.parent_index == -1 ||
         links[link.parent_index].rigid_group != link.rigid_group) &&
        !group_roots.insert(link.rigid_group).second) {
      throw std::invalid_argument("source rigid groups must be connected");
    }
  }
}

bool SameSourceLink(const CollisionSourceLink &left,
                    const CollisionSourceLink &right) {
  return left.name == right.name && left.parent_index == right.parent_index &&
         left.rigid_group == right.rigid_group;
}

void ValidateAttachmentInputs(
    const Eigen::Ref<const Eigen::Matrix4d> &local_transform,
    const Eigen::Ref<const Eigen::MatrixXd> &origin_jacobian,
    const Eigen::Ref<const Eigen::MatrixXd> &angular_jacobian) {
  if (origin_jacobian.rows() != 3 || angular_jacobian.rows() != 3 ||
      origin_jacobian.cols() != angular_jacobian.cols()) {
    ThrowInvalidDimensions("attachment Jacobians must have matching shapes (3,n)");
  }
  if (!local_transform.allFinite() || !origin_jacobian.allFinite() ||
      !angular_jacobian.allFinite()) {
    throw std::invalid_argument("attachment transform and Jacobians must be finite");
  }
}

template <typename Previous, typename Current>
bool SameShape(const Previous &previous, const Current &current) {
  return previous.rows() == current.rows() &&
         previous.cols() == current.cols();
}

template <typename Previous, typename Current>
bool ExactlyEqual(const Previous &previous, const Current &current) {
  return SameShape(previous, current) &&
         (previous.size() == 0 ||
          (previous - current).cwiseAbs().maxCoeff() <= 1e-12);
}

template <typename Previous, typename Current>
bool MeaningfullyChanged(const Previous &previous, const Current &current) {
  return !SameShape(previous, current) ||
         (previous.size() > 0 &&
          (previous - current).cwiseAbs().maxCoeff() >
              kAttachmentUpdateTolerance);
}

using VerticesBySource = std::map<int, std::vector<RobotCollisionVertex>>;

void AppendAllVertices(const VerticesBySource &vertices_by_link,
                       const std::vector<int> &links,
                       std::vector<RobotCollisionVertex> *vertices) {
  for (const int link_index : links) {
    const auto &link_vertices = vertices_by_link.at(link_index);
    vertices->insert(vertices->end(), link_vertices.begin(),
                     link_vertices.end());
  }
}

void AppendFirstVertices(const VerticesBySource &vertices_by_link,
                         const std::vector<int> &links, const int max_vertices,
                         std::map<int, int> *next_vertex_by_link,
                         std::vector<RobotCollisionVertex> *vertices) {
  for (const int link_index : links) {
    if (static_cast<int>(vertices->size()) >= max_vertices) {
      break;
    }
    vertices->push_back(vertices_by_link.at(link_index).front());
    (*next_vertex_by_link)[link_index] = 1;
  }
}

void AppendRoundRobinVertices(const VerticesBySource &vertices_by_link,
                              const std::vector<int> &links,
                              const int max_vertices,
                              std::map<int, int> *next_vertex_by_link,
                              std::vector<RobotCollisionVertex> *vertices) {
  bool appended = true;
  while (static_cast<int>(vertices->size()) < max_vertices && appended) {
    appended = false;
    for (const int link_index : links) {
      if (static_cast<int>(vertices->size()) >= max_vertices) {
        break;
      }
      const auto &link_vertices = vertices_by_link.at(link_index);
      int &next_vertex = (*next_vertex_by_link)[link_index];
      if (next_vertex >= static_cast<int>(link_vertices.size())) {
        continue;
      }
      vertices->push_back(
          link_vertices[static_cast<std::size_t>(next_vertex++)]);
      appended = true;
    }
  }
}

// One vertex per source first (priority sources leading), then priority
// sources round-robin, then lower-priority sources round-robin from a
// rotating offset so successive calls sample different vertices.
std::vector<RobotCollisionVertex>
BudgetedVertices(const VerticesBySource &vertices_by_link,
                 const std::vector<int> &priority_links,
                 const std::vector<int> &lower_priority_links,
                 const int max_vertices, const int lower_priority_offset) {
  std::vector<RobotCollisionVertex> vertices;
  vertices.reserve(static_cast<std::size_t>(max_vertices));
  std::map<int, int> next_vertex_by_link;
  AppendFirstVertices(vertices_by_link, priority_links, max_vertices,
                      &next_vertex_by_link, &vertices);
  AppendFirstVertices(vertices_by_link, lower_priority_links, max_vertices,
                      &next_vertex_by_link, &vertices);
  AppendRoundRobinVertices(vertices_by_link, priority_links, max_vertices,
                           &next_vertex_by_link, &vertices);
  if (static_cast<int>(vertices.size()) < max_vertices) {
    const int offset = lower_priority_offset < 0 ? 0 : lower_priority_offset;
    for (const int link_index : lower_priority_links) {
      const auto &link_vertices = vertices_by_link.at(link_index);
      next_vertex_by_link[link_index] =
          std::min(static_cast<int>(link_vertices.size()),
                   offset % std::max(static_cast<int>(link_vertices.size()), 1));
    }
    AppendRoundRobinVertices(vertices_by_link, lower_priority_links,
                             max_vertices, &next_vertex_by_link, &vertices);
  }
  return vertices;
}

} // namespace

struct PrimitiveFclCollisionChecker::GeometryRecord {
  int link_index{-1};
  int source_link_index{-1};
  Eigen::Matrix4d local_transform{Eigen::Matrix4d::Identity()};
  Eigen::MatrixXd origin_jacobian;
  Eigen::MatrixXd angular_jacobian;
  std::uint64_t pose_revision{0u};
  Eigen::Vector3d local_center{Eigen::Vector3d::Zero()};
  Eigen::Vector3d world_center{Eigen::Vector3d::Zero()};
  double bounding_radius{0.0};
  Eigen::MatrixXd local_vertices;
  Eigen::Matrix4d world_transform{Eigen::Matrix4d::Identity()};
  std::shared_ptr<fcl::CollisionGeometry<double>> geometry;
  std::unique_ptr<fcl::CollisionObjectd> object;
};

struct PrimitiveFclCollisionChecker::PairRowQuery {
  KinematicChain &chain;
  const Eigen::Ref<const Eigen::VectorXd> &q;
  double env_influence_distance;
  double env_min_distance;
  double self_influence_distance;
  double self_min_distance;
  double cbf_alpha;
  bool reduce_self_rows;
  DistanceRequests requests;
  std::vector<RowScratch> rows;
  BestRowsBySourcePair best_self_rows;
  int env_candidate_pairs{0};
  int env_exact_queries{0};
  int self_candidate_pairs{0};
  int self_exact_queries{0};
};

PrimitiveFclCollisionChecker::PrimitiveFclCollisionChecker() = default;
PrimitiveFclCollisionChecker::~PrimitiveFclCollisionChecker() = default;

void PrimitiveFclCollisionChecker::SetEnvironmentMinDistanceOverride(
    const std::vector<int> &source_link_indices, double min_distance) {
  env_min_override_by_source_link_.clear();
  env_min_override_distance_ = min_distance;
  if (min_distance <= 0.0 || source_link_indices.empty()) {
    return;
  }
  env_min_override_by_source_link_.assign(source_links_.size(), 0);
  for (const int index : source_link_indices) {
    if (index < 0 || index >= static_cast<int>(source_links_.size())) {
      throw std::out_of_range("environment override names an unknown source link");
    }
    env_min_override_by_source_link_[index] = 1;
  }
}

double PrimitiveFclCollisionChecker::EnvironmentMinDistance(
    int source_link_index, double default_min) const {
  const bool overridden =
      source_link_index >= 0 &&
      source_link_index < static_cast<int>(env_min_override_by_source_link_.size()) &&
      env_min_override_by_source_link_[source_link_index] != 0;
  return overridden ? env_min_override_distance_ : default_min;
}

void PrimitiveFclCollisionChecker::ConfigureSourceLinks(
    const std::vector<CollisionSourceLink> &links) {
  if (source_links_frozen_) {
    throw std::logic_error("source links are frozen after geometry registration");
  }
  if (links.empty() ||
      links.size() > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    throw std::invalid_argument("source links must be a nonempty indexed tree");
  }
  if (!disabled_self_collision_link_pairs_.empty() ||
      !esdf_excluded_link_indices_.empty()) {
    throw std::logic_error("clear legacy anchor filters before configuring sources");
  }
  ValidateSourceLinkEntries(links);
  ValidateSourceLinksAcyclic(links);
  ValidateRigidGroupsConnected(links);
  if (source_links_.size() == links.size() &&
      std::equal(links.begin(), links.end(), source_links_.begin(),
                 SameSourceLink)) {
    return;
  }
  // All validation/allocation precedes mutation. Filters refer to this table,
  // so a replacement before registration starts with empty source filters.
  auto new_links = links;
  source_links_.swap(new_links);
  disabled_self_collision_source_pairs_.clear();
  esdf_excluded_source_link_indices_.clear();
  esdf_priority_source_link_indices_.clear();
  self_pair_schedule_dirty_ = true;
  ++topology_revision_;
}

void PrimitiveFclCollisionChecker::ValidateSourceLinkIndex(
    const int source_link_index) const {
  if (source_links_.empty()) {
    throw std::logic_error("configure source links before assigning source IDs");
  }
  if (source_link_index < 0 ||
      source_link_index >= static_cast<int>(source_links_.size())) {
    throw std::out_of_range("source link index out of range");
  }
}

void PrimitiveFclCollisionChecker::ValidateRobotSources() const {
  if (source_links_.empty()) {
    return;
  }
  for (int index = 0; index < robot_geometry_count(); ++index) {
    if (robot_records_[index].source_link_index < 0) {
      throw std::logic_error("robot geometry " + std::to_string(index) +
                             " has no assigned source link");
    }
  }
  // Obstacles added at runtime need not have a URDF source.
}

void PrimitiveFclCollisionChecker::SetRobotGeometrySource(
    const int geometry_index, const int source_link_index) {
  if (geometry_index < 0 || geometry_index >= robot_geometry_count()) {
    throw std::out_of_range("robot geometry index out of range");
  }
  ValidateSourceLinkIndex(source_link_index);
  auto &record = robot_records_[geometry_index];
  if (record.source_link_index != source_link_index) {
    record.source_link_index = source_link_index;
    self_pair_schedule_dirty_ = true;
    ++topology_revision_;
  }
}

void PrimitiveFclCollisionChecker::SetObstacleGeometrySource(
    const int obstacle_index, const int source_link_index) {
  if (obstacle_index < 0 || obstacle_index >= obstacle_count()) {
    throw std::out_of_range("obstacle geometry index out of range");
  }
  ValidateSourceLinkIndex(source_link_index);
  auto &record = obstacle_records_[obstacle_index];
  if (record.source_link_index != source_link_index) {
    record.source_link_index = source_link_index;
    ++topology_revision_;
  }
}

void PrimitiveFclCollisionChecker::SetDisabledSelfCollisionSourcePairs(
    const std::vector<std::pair<int, int>> &pairs) {
  if (source_links_.empty()) {
    throw std::logic_error("configure source links before setting source filters");
  }
  std::set<std::pair<int, int>> disabled_pairs;
  for (const auto &[source_a, source_b] : pairs) {
    ValidateSourceLinkIndex(source_a);
    ValidateSourceLinkIndex(source_b);
    disabled_pairs.insert(std::minmax(source_a, source_b));
  }
  if (disabled_pairs != disabled_self_collision_source_pairs_) {
    disabled_self_collision_source_pairs_.swap(disabled_pairs);
    self_pair_schedule_dirty_ = true;
    ++topology_revision_;
  }
}

void PrimitiveFclCollisionChecker::SetEsdfExcludedSourceLinkIndices(
    const std::vector<int> &link_indices) {
  if (source_links_.empty()) {
    throw std::logic_error("configure source links before setting source filters");
  }
  std::set<int> indices;
  for (const int index : link_indices) {
    ValidateSourceLinkIndex(index);
    indices.insert(index);
  }
  if (indices != esdf_excluded_source_link_indices_) {
    esdf_excluded_source_link_indices_.swap(indices);
    ++topology_revision_;
  }
}

bool PrimitiveFclCollisionChecker::IsEsdfPrioritySourceLink(
    const int source_link_index) const {
  return esdf_priority_source_link_indices_.count(source_link_index) != 0u;
}

void PrimitiveFclCollisionChecker::SetEsdfPrioritySourceLinkIndices(
    const std::vector<int> &link_indices) {
  if (source_links_.empty()) {
    throw std::logic_error("configure source links before setting source filters");
  }
  std::set<int> indices;
  for (const int index : link_indices) {
    ValidateSourceLinkIndex(index);
    indices.insert(index);
  }
  if (indices != esdf_priority_source_link_indices_) {
    esdf_priority_source_link_indices_.swap(indices);
    ++topology_revision_;
  }
}

int PrimitiveFclCollisionChecker::robot_geometry_count() const {
  return static_cast<int>(robot_records_.size());
}

int PrimitiveFclCollisionChecker::obstacle_count() const {
  return static_cast<int>(obstacle_records_.size());
}

std::vector<std::uint64_t>
PrimitiveFclCollisionChecker::robot_pose_revisions() const {
  ValidateRobotSources();
  std::vector<std::uint64_t> revisions;
  revisions.reserve(robot_records_.size());
  for (const auto &record : robot_records_) {
    revisions.push_back(record.pose_revision);
  }
  return revisions;
}

int PrimitiveFclCollisionChecker::EnvironmentPairCount() const {
  ValidateRobotSources();
  return robot_geometry_count() * obstacle_count();
}

int PrimitiveFclCollisionChecker::SelfPairCount() const {
  EnsureSelfPairSchedule();
  return static_cast<int>(self_pair_schedule_.size());
}

bool PrimitiveFclCollisionChecker::SourcesAreAdjacent(
    const int source_a, const int source_b) const {
  if (source_a == source_b || source_links_[source_a].rigid_group ==
                                  source_links_[source_b].rigid_group) {
    return true;
  }
  const auto near_ancestor = [this](int ancestor, int descendant) {
    for (int edge = 0; edge < 2; ++edge) {
      descendant = source_links_[descendant].parent_index;
      if (descendant < 0) {
        return false;
      }
      if (descendant == ancestor) {
        return true;
      }
    }
    return false;
  };
  return near_ancestor(source_a, source_b) ||
         near_ancestor(source_b, source_a);
}

void PrimitiveFclCollisionChecker::EnsureSelfPairSchedule() const {
  ValidateRobotSources();
  if (!self_pair_schedule_dirty_) {
    return;
  }
  self_pair_schedule_.clear();
  for (int index_a = 0; index_a < static_cast<int>(robot_records_.size());
       ++index_a) {
    const int link_a = robot_records_[index_a].link_index;
    for (int index_b = index_a + 1;
         index_b < static_cast<int>(robot_records_.size()); ++index_b) {
      const int link_b = robot_records_[index_b].link_index;
      if (!source_links_.empty()) {
        const int source_a = robot_records_[index_a].source_link_index;
        const int source_b = robot_records_[index_b].source_link_index;
        if (SourcesAreAdjacent(source_a, source_b) ||
            disabled_self_collision_source_pairs_.count(
                std::minmax(source_a, source_b)) != 0u) {
          continue;
        }
      } else {
        if (link_a == link_b || std::abs(link_a - link_b) < 3 ||
            disabled_self_collision_link_pairs_.count(
                std::minmax(link_a, link_b)) != 0u) {
          continue;
        }
      }
      self_pair_schedule_.emplace_back(index_a, index_b);
    }
  }
  self_pair_schedule_dirty_ = false;
}

std::vector<RobotCollisionSphere>
PrimitiveFclCollisionChecker::RobotCollisionSpheres(
    KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q) {
  UpdateWorldTransforms(chain, q);
  std::vector<RobotCollisionSphere> spheres;
  spheres.reserve(robot_records_.size());
  for (const auto &record : robot_records_) {
    spheres.push_back(RobotCollisionSphere{
        record.link_index, record.local_center, record.world_center,
      record.bounding_radius, record.source_link_index});
  }
  return spheres;
}

std::vector<std::pair<int, int>>
PrimitiveFclCollisionChecker::SelfPairLinkKeysForWindow(
    const int self_pair_start, const int self_pair_count) const {
  auto keys = SelfPairGeometryKeysForWindow(self_pair_start, self_pair_count);
  for (auto &key : keys) {
    const int link_a = robot_records_[key.first].link_index;
    const int link_b = robot_records_[key.second].link_index;
    key = std::minmax(link_a, link_b);
  }
  return keys;
}

std::vector<std::pair<int, int>>
PrimitiveFclCollisionChecker::SelfPairGeometryKeysForWindow(
    const int self_pair_start, const int self_pair_count) const {
  const int self_total = SelfPairCount();
  const int pairs_to_check = std::min(std::max(self_pair_count, 0), self_total);
  std::vector<std::pair<int, int>> keys;
  if (pairs_to_check == 0) {
    return keys;
  }
  keys.reserve(pairs_to_check);
  int start = self_pair_start % self_total;
  if (start < 0) {
    start += self_total;
  }
  // Copy at most two spans, preserving schedule order even across a wrap.
  // Subtract before adding so large starts/counts cannot overflow an index.
  const int tail_count = std::min(pairs_to_check, self_total - start);
  const int wrapped_count = pairs_to_check - tail_count;
  keys.insert(keys.end(), self_pair_schedule_.begin(),
              self_pair_schedule_.begin() + wrapped_count);
  keys.insert(keys.end(), self_pair_schedule_.begin() + start,
              self_pair_schedule_.begin() + start + tail_count);
  return keys;
}

std::vector<int> PrimitiveFclCollisionChecker::SelfPairIndicesForGeometries(
    const std::vector<int> &geometry_indices) const {
  std::vector<bool> selected(robot_records_.size(), false);
  for (const int index : geometry_indices) {
    if (index < 0 || index >= robot_geometry_count()) {
      throw std::out_of_range("robot geometry index out of range");
    }
    selected[index] = true;
  }
  EnsureSelfPairSchedule();
  std::vector<int> indices;
  for (int index = 0; index < static_cast<int>(self_pair_schedule_.size());
       ++index) {
    const auto &[first, second] = self_pair_schedule_[index];
    if (selected[first] || selected[second]) {
      indices.push_back(index);
    }
  }
  return indices;
}

void PrimitiveFclCollisionChecker::ClearRobotGeometries() {
  if (!robot_records_.empty()) {
    robot_records_.clear();
    self_pair_schedule_dirty_ = true;
    ++topology_revision_;
  }
}

void PrimitiveFclCollisionChecker::ClearObstacles() {
  if (!obstacle_records_.empty()) {
    obstacle_records_.clear();
    ++topology_revision_;
  }
}

void PrimitiveFclCollisionChecker::RemoveObstacle(const int obstacle_index) {
  if (obstacle_index < 0 || obstacle_index >= obstacle_count()) {
    throw std::out_of_range("obstacle geometry index out of range");
  }
  obstacle_records_.erase(obstacle_records_.begin() + obstacle_index);
  ++topology_revision_;
}

void PrimitiveFclCollisionChecker::SetObstaclePose(
    const int obstacle_index, const Eigen::Ref<const Eigen::VectorXd> &pose_xyzw) {
  if (obstacle_index < 0 || obstacle_index >= obstacle_count()) {
    throw std::out_of_range("obstacle geometry index out of range");
  }
  // UpdateWorldTransforms applies the obstacle transform on the next query.
  obstacle_records_[obstacle_index].local_transform = PoseXyzwToMatrix(pose_xyzw);
  ++pose_revision_;
}

Eigen::Matrix4d PrimitiveFclCollisionChecker::ObstacleTransform(
    const int obstacle_index) const {
  if (obstacle_index < 0 || obstacle_index >= obstacle_count()) {
    throw std::out_of_range("obstacle geometry index out of range");
  }
  return obstacle_records_[obstacle_index].local_transform;
}

void PrimitiveFclCollisionChecker::SetDisabledSelfCollisionLinkPairs(
    const std::vector<std::pair<int, int>> &pairs) {
  if (!source_links_.empty() && !pairs.empty()) {
    throw std::logic_error("use source pairs instead of legacy anchor filters");
  }
  std::set<std::pair<int, int>> disabled_pairs;
  for (const auto &[link_a, link_b] : pairs) {
    disabled_pairs.insert(std::minmax(link_a, link_b));
  }
  if (disabled_pairs != disabled_self_collision_link_pairs_) {
    disabled_self_collision_link_pairs_ = std::move(disabled_pairs);
    self_pair_schedule_dirty_ = true;
    ++topology_revision_;
  }
}

void PrimitiveFclCollisionChecker::AddRecord(
    std::vector<GeometryRecord> *records, const int link_index,
    std::shared_ptr<fcl::CollisionGeometry<double>> geometry,
    const Eigen::Matrix4d &local_transform, const Eigen::Vector3d &local_center,
    const double bounding_radius) {
  if (records == nullptr || geometry == nullptr) {
    throw std::invalid_argument("invalid FCL geometry record");
  }
  GeometryRecord record;
  record.link_index = link_index;
  record.local_transform = local_transform;
  record.local_center = local_center;
  record.bounding_radius = bounding_radius;
  record.geometry = std::move(geometry);
  record.object = std::make_unique<fcl::CollisionObjectd>(record.geometry);
  record.object->setTransform(ToFclTransform(local_transform));
  record.world_center =
      (local_transform * Eigen::Vector4d(local_center.x(), local_center.y(),
                                         local_center.z(), 1.0))
          .head<3>();
  records->push_back(std::move(record));
  source_links_frozen_ = true;
  if (records == &robot_records_) {
    self_pair_schedule_dirty_ = true;
  }
  ++topology_revision_;
}

std::shared_ptr<fcl::CollisionGeometry<double>>
PrimitiveFclCollisionChecker::MakePrimitiveGeometry(const int geometry_type,
                                                    const Eigen::Vector3d &size,
                                                    const double radius,
                                                    const double length) {
  switch (static_cast<FclGeometryType>(geometry_type)) {
  case FclGeometryType::kSphere:
    return std::make_shared<fcl::Sphered>(radius);
  case FclGeometryType::kBox:
    return std::make_shared<fcl::Boxd>(size[0], size[1], size[2]);
  case FclGeometryType::kCylinder:
    return std::make_shared<fcl::Cylinderd>(radius, length);
  case FclGeometryType::kCapsule:
    return std::make_shared<fcl::Capsuled>(radius, length);
  default:
    throw std::invalid_argument("unsupported primitive FCL geometry type");
  }
}

std::shared_ptr<fcl::CollisionGeometry<double>>
PrimitiveFclCollisionChecker::MakeMeshGeometry(
    const Eigen::Ref<const Eigen::MatrixXd> &vertices,
    const Eigen::Ref<const Eigen::MatrixXi> &faces) {
  if (vertices.cols() != 3 || faces.cols() != 3 || vertices.rows() <= 0 ||
      faces.rows() <= 0) {
    ThrowInvalidDimensions("mesh vertices and faces must have shapes (N,3)");
  }
  using BvhModel = fcl::BVHModel<fcl::OBBRSSd>;
  auto model = std::make_shared<BvhModel>();
  std::vector<fcl::Vector3d> points;
  std::vector<fcl::Triangle> triangles;
  points.reserve(static_cast<size_t>(vertices.rows()));
  triangles.reserve(static_cast<size_t>(faces.rows()));
  for (int i = 0; i < vertices.rows(); ++i) {
    points.emplace_back(vertices(i, 0), vertices(i, 1), vertices(i, 2));
  }
  for (int i = 0; i < faces.rows(); ++i) {
    triangles.emplace_back(faces(i, 0), faces(i, 1), faces(i, 2));
  }
  model->beginModel(static_cast<int>(triangles.size()),
                    static_cast<int>(points.size()));
  model->addSubModel(points, triangles);
  model->endModel();
  return model;
}

void PrimitiveFclCollisionChecker::AddRobotPrimitive(
    const int link_index, const int geometry_type,
    const Eigen::Ref<const Eigen::Matrix4d> &local_transform,
    const Eigen::Ref<const Eigen::Vector3d> &size, const double radius,
    const double length) {
  double bound = radius;
  if (static_cast<FclGeometryType>(geometry_type) == FclGeometryType::kBox) {
    bound = 0.5 * size.norm();
  } else if (static_cast<FclGeometryType>(geometry_type) ==
                 FclGeometryType::kCylinder ||
             static_cast<FclGeometryType>(geometry_type) ==
                 FclGeometryType::kCapsule) {
    bound = std::sqrt(radius * radius + 0.25 * length * length);
    if (static_cast<FclGeometryType>(geometry_type) ==
        FclGeometryType::kCapsule) {
      bound += radius;
    }
  }
  AddRecord(&robot_records_, link_index,
            MakePrimitiveGeometry(geometry_type, size, radius, length),
            local_transform, Eigen::Vector3d::Zero(), bound);
  if (static_cast<FclGeometryType>(geometry_type) == FclGeometryType::kBox) {
    // ESDF witnesses come from vertices: a box contributes its corners and face centres.
    const Eigen::Vector3d half = 0.5 * size;
    Eigen::MatrixXd samples(14, 3);
    int row = 0;
    for (const double sx : {-1.0, 1.0}) {
      for (const double sy : {-1.0, 1.0}) {
        for (const double sz : {-1.0, 1.0}) {
          samples.row(row++) = (half.array() * Eigen::Array3d(sx, sy, sz)).matrix().transpose();
        }
      }
    }
    for (int axis = 0; axis < 3; ++axis) {
      for (const double sign : {-1.0, 1.0}) {
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        center[axis] = sign * half[axis];
        samples.row(row++) = center.transpose();
      }
    }
    robot_records_.back().local_vertices = samples;
  }
}

void PrimitiveFclCollisionChecker::AddRobotMesh(
    const int link_index,
    const Eigen::Ref<const Eigen::Matrix4d> &local_transform,
    const Eigen::Ref<const Eigen::MatrixXd> &vertices,
    const Eigen::Ref<const Eigen::MatrixXi> &faces) {
  const Eigen::Vector3d min_corner = vertices.colwise().minCoeff().transpose();
  const Eigen::Vector3d max_corner = vertices.colwise().maxCoeff().transpose();
  const Eigen::Vector3d center = 0.5 * (min_corner + max_corner);
  double radius = 0.0;
  for (int i = 0; i < vertices.rows(); ++i) {
    radius = std::max(radius, (vertices.row(i).transpose() - center).norm());
  }
  AddRecord(&robot_records_, link_index, MakeMeshGeometry(vertices, faces),
            local_transform, center, radius);
  robot_records_.back().local_vertices = vertices;
}

std::vector<RobotCollisionVertex>
PrimitiveFclCollisionChecker::RobotCollisionMeshVertices(
    KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
    const int max_vertices, const int lower_priority_offset) {
  UpdateWorldTransforms(chain, q);
  // Budget/filter identities are sources in explicit mode; only FK and
  // Jacobians continue to use the record's anchor link index. Priority
  // filters exist only in explicit mode, so legacy anchors are never
  // prioritized.
  const auto &excluded_links = source_links_.empty()
                                   ? esdf_excluded_link_indices_
                                   : esdf_excluded_source_link_indices_;
  const auto &prioritized_links = esdf_priority_source_link_indices_;
  VerticesBySource vertices_by_link;
  for (int geometry_index = 0;
       geometry_index < static_cast<int>(robot_records_.size());
       ++geometry_index) {
    const auto &record = robot_records_[geometry_index];
    const int identity = record.source_link_index >= 0
                             ? record.source_link_index : record.link_index;
    if (excluded_links.count(identity) != 0u) {
      continue;
    }
    for (int vertex_index = 0; vertex_index < record.local_vertices.rows();
         ++vertex_index) {
      RobotCollisionVertex vertex{
          geometry_index, vertex_index, record.link_index,
          (record.world_transform *
           Eigen::Vector4d(record.local_vertices(vertex_index, 0),
                           record.local_vertices(vertex_index, 1),
                           record.local_vertices(vertex_index, 2), 1.0))
              .head<3>(),
          record.source_link_index};
      if (vertices_by_link[identity].empty()) {
        vertices_by_link[identity].reserve(
            static_cast<std::size_t>(record.local_vertices.rows()));
      }
      vertices_by_link[identity].push_back(vertex);
    }
  }
  std::vector<int> priority_links;
  std::vector<int> lower_priority_links;
  for (const auto &[link_index, unused_vertices] : vertices_by_link) {
    (void)unused_vertices;
    if (prioritized_links.count(link_index) != 0u) {
      priority_links.push_back(link_index);
    } else {
      lower_priority_links.push_back(link_index);
    }
  }
  if (max_vertices > 0) {
    return BudgetedVertices(vertices_by_link, priority_links,
                            lower_priority_links, max_vertices,
                            lower_priority_offset);
  }
  std::vector<RobotCollisionVertex> vertices;
  AppendAllVertices(vertices_by_link, priority_links, &vertices);
  AppendAllVertices(vertices_by_link, lower_priority_links, &vertices);
  return vertices;
}

void PrimitiveFclCollisionChecker::UpdateRobotLocalTransform(
    const int geometry_index,
    const Eigen::Ref<const Eigen::Matrix4d> &local_transform) {
  if (geometry_index < 0 ||
      geometry_index >= static_cast<int>(robot_records_.size())) {
    throw std::out_of_range("robot geometry index out of range");
  }
  auto &record = robot_records_[geometry_index];
  record.local_transform = local_transform;
  // This compatibility API has no derivative metadata or eager refresh.
  record.origin_jacobian.resize(0, 0);
  record.angular_jacobian.resize(0, 0);
}

void PrimitiveFclCollisionChecker::UpdateRobotAttachment(
    const int geometry_index,
    const Eigen::Ref<const Eigen::Matrix4d> &local_transform,
    const Eigen::Ref<const Eigen::MatrixXd> &origin_jacobian,
    const Eigen::Ref<const Eigen::MatrixXd> &angular_jacobian) {
  if (geometry_index < 0 || geometry_index >= robot_geometry_count()) {
    throw std::out_of_range("robot geometry index out of range");
  }
  ValidateAttachmentInputs(local_transform, origin_jacobian, angular_jacobian);
  auto &record = robot_records_[geometry_index];
  if (ExactlyEqual(record.local_transform, local_transform) &&
      ExactlyEqual(record.origin_jacobian, origin_jacobian) &&
      ExactlyEqual(record.angular_jacobian, angular_jacobian)) {
    return;
  }
  const bool pose_changed =
      MeaningfullyChanged(record.local_transform, local_transform) ||
      MeaningfullyChanged(record.origin_jacobian, origin_jacobian) ||
      MeaningfullyChanged(record.angular_jacobian, angular_jacobian);
  // Allocate both before changing any record state.
  Eigen::MatrixXd new_origin = origin_jacobian;
  Eigen::MatrixXd new_angular = angular_jacobian;
  record.local_transform = local_transform;
  record.origin_jacobian.swap(new_origin);
  record.angular_jacobian.swap(new_angular);
  if (pose_changed) {
    ++record.pose_revision;
    ++pose_revision_;
  }
}

Eigen::MatrixXd PrimitiveFclCollisionChecker::PositionJacobianForGeometry(
    KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
    const int geometry_index,
    const Eigen::Ref<const Eigen::Vector3d> &point_world) {
  ValidateRobotSources();
  if (geometry_index < 0 || geometry_index >= robot_geometry_count()) {
    throw std::out_of_range("robot geometry index out of range");
  }
  const auto &record = robot_records_[geometry_index];
  Eigen::MatrixXd result =
      chain.PositionJacobianAtPoint(q, record.link_index, point_world);
  if (record.origin_jacobian.cols() == 0) {
    return result;
  }
  if (record.origin_jacobian.cols() != chain.num_dof()) {
    ThrowInvalidDimensions("attachment Jacobian columns do not match chain DOF");
  }
  // Obtain the CURRENT anchor, independent of cached FCL world transforms.
  const Eigen::Matrix4d anchor =
      TransformFromRows(chain.LinkTransforms(q), record.link_index);
  const Eigen::Matrix3d rotation = anchor.block<3, 3>(0, 0);
  const Eigen::Vector3d point_anchor =
      rotation.transpose() * (point_world - anchor.block<3, 1>(0, 3));
  const Eigen::Vector3d offset =
      point_anchor - record.local_transform.block<3, 1>(0, 3);
  Eigen::MatrixXd extra = record.origin_jacobian;
  for (Eigen::Index col = 0; col < extra.cols(); ++col) {
    const Eigen::Vector3d angular = record.angular_jacobian.col(col);
    extra.col(col) += angular.cross(offset);
  }
  result.noalias() += rotation * extra;
  return result;
}

void PrimitiveFclCollisionChecker::AddObstaclePrimitive(
    const int geometry_type, const Eigen::Ref<const Eigen::VectorXd> &pose_xyzw,
    const Eigen::Ref<const Eigen::Vector3d> &size, const double radius,
    const double length) {
  const Eigen::Matrix4d world_transform = PoseXyzwToMatrix(pose_xyzw);
  double bound = radius;
  if (static_cast<FclGeometryType>(geometry_type) == FclGeometryType::kBox) {
    bound = 0.5 * size.norm();
  } else if (static_cast<FclGeometryType>(geometry_type) ==
                 FclGeometryType::kCylinder ||
             static_cast<FclGeometryType>(geometry_type) ==
                 FclGeometryType::kCapsule) {
    bound = std::sqrt(radius * radius + 0.25 * length * length);
    if (static_cast<FclGeometryType>(geometry_type) ==
        FclGeometryType::kCapsule) {
      bound += radius;
    }
  }
  AddRecord(&obstacle_records_, -1,
            MakePrimitiveGeometry(geometry_type, size, radius, length),
            world_transform, Eigen::Vector3d::Zero(), bound);
}

void PrimitiveFclCollisionChecker::AddObstacleMesh(
    const Eigen::Ref<const Eigen::Matrix4d> &world_transform,
    const Eigen::Ref<const Eigen::MatrixXd> &vertices,
    const Eigen::Ref<const Eigen::MatrixXi> &faces) {
  const Eigen::Vector3d min_corner = vertices.colwise().minCoeff().transpose();
  const Eigen::Vector3d max_corner = vertices.colwise().maxCoeff().transpose();
  const Eigen::Vector3d center = 0.5 * (min_corner + max_corner);
  double radius = 0.0;
  for (int i = 0; i < vertices.rows(); ++i) {
    radius = std::max(radius, (vertices.row(i).transpose() - center).norm());
  }
  AddRecord(&obstacle_records_, -1, MakeMeshGeometry(vertices, faces),
            world_transform, center, radius);
}

void PrimitiveFclCollisionChecker::UpdateWorldTransforms(
    KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q) {
  ValidateRobotSources();
  if (q.size() != chain.num_dof()) {
    ThrowInvalidDimensions("joint vector size does not match native chain DOF");
  }
  const Eigen::MatrixXd link_transforms = chain.LinkTransforms(q);
  for (auto &record : robot_records_) {
    if (record.origin_jacobian.cols() != 0 &&
        record.origin_jacobian.cols() != chain.num_dof()) {
      ThrowInvalidDimensions("attachment Jacobian columns do not match chain DOF");
    }
    if (record.link_index < 0 || record.link_index >= link_transforms.rows()) {
      ThrowInvalidDimensions("robot geometry link index out of range");
    }
    const Eigen::Matrix4d link_transform =
        TransformFromRows(link_transforms, record.link_index);
    const Eigen::Matrix4d world_transform =
        link_transform * record.local_transform;
    record.world_transform = world_transform;
    record.object->setTransform(ToFclTransform(world_transform));
    record.object->computeAABB();
    record.world_center =
        (world_transform * Eigen::Vector4d(record.local_center.x(),
                                           record.local_center.y(),
                                           record.local_center.z(), 1.0))
            .head<3>();
  }
  for (auto &record : obstacle_records_) {
    record.object->setTransform(ToFclTransform(record.local_transform));
    record.object->computeAABB();
    record.world_center =
        (record.local_transform * Eigen::Vector4d(record.local_center.x(),
                                                  record.local_center.y(),
                                                  record.local_center.z(), 1.0))
            .head<3>();
  }
}

void PrimitiveFclCollisionChecker::SetEsdfExcludedLinkIndices(
    const std::vector<int> &link_indices) {
  if (!source_links_.empty() && !link_indices.empty()) {
    throw std::logic_error("use source indices instead of legacy anchor filters");
  }
  std::set<int> indices(link_indices.begin(), link_indices.end());
  if (indices != esdf_excluded_link_indices_) {
    esdf_excluded_link_indices_.swap(indices);
    ++topology_revision_;
  }
}

FclCollisionRows PrimitiveFclCollisionChecker::ComputeRows(
    KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
    const double env_influence_distance, const double env_min_distance,
    const double self_influence_distance, const double self_min_distance,
    const double cbf_alpha, const bool enable_env_collision,
    const bool enable_self_collision) {
  return ComputeRowsForPairWindow(
      chain, q, env_influence_distance, env_min_distance,
      self_influence_distance, self_min_distance, cbf_alpha,
      enable_env_collision, enable_self_collision, 0, EnvironmentPairCount(), 0,
      SelfPairCount());
}

FclCollisionRows PrimitiveFclCollisionChecker::ComputeRowsForPairWindow(
    KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
    const double env_influence_distance, const double env_min_distance,
    const double self_influence_distance, const double self_min_distance,
    const double cbf_alpha, const bool enable_env_collision,
    const bool enable_self_collision, const int env_pair_start,
    const int env_pair_count, const int self_pair_start,
    const int self_pair_count) {
  return ComputeRowsForPairWindowImpl(
      chain, q, env_influence_distance, env_min_distance,
      self_influence_distance, self_min_distance, cbf_alpha,
      enable_env_collision, enable_self_collision, env_pair_start,
      env_pair_count, self_pair_start, self_pair_count, true);
}

FclCollisionRows PrimitiveFclCollisionChecker::ComputeGeometryRowsForPairWindow(
    KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
    const double env_influence_distance, const double env_min_distance,
    const double self_influence_distance, const double self_min_distance,
    const double cbf_alpha, const bool enable_env_collision,
    const bool enable_self_collision, const int env_pair_start,
    const int env_pair_count, const int self_pair_start,
    const int self_pair_count) {
  return ComputeRowsForPairWindowImpl(
      chain, q, env_influence_distance, env_min_distance,
      self_influence_distance, self_min_distance, cbf_alpha,
      enable_env_collision, enable_self_collision, env_pair_start,
      env_pair_count, self_pair_start, self_pair_count, false);
}

FclCollisionRows PrimitiveFclCollisionChecker::ComputeGeometryRowsForPairIndices(
    KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
    const double env_influence_distance, const double env_min_distance,
    const double self_influence_distance, const double self_min_distance,
    const double cbf_alpha, const std::vector<int> &env_pair_indices,
    const std::vector<int> &self_pair_indices) {
  const auto validated_indices = [](const std::vector<int> &input, int total) {
    std::vector<int> indices = input;
    for (const int index : indices) {
      if (index < 0 || index >= total) {
        throw std::out_of_range("collision pair index out of range");
      }
    }
    std::sort(indices.begin(), indices.end());
    indices.erase(std::unique(indices.begin(), indices.end()), indices.end());
    return indices;
  };
  const auto env_indices =
      validated_indices(env_pair_indices, EnvironmentPairCount());
  const auto self_indices =
      validated_indices(self_pair_indices, SelfPairCount());
  return ComputeRowsForPairWindowImpl(
      chain, q, env_influence_distance, env_min_distance,
      self_influence_distance, self_min_distance, cbf_alpha, true, true,
      0, 0, 0, 0, false, &env_indices, &self_indices);
}

FclCollisionRows PrimitiveFclCollisionChecker::ComputeRowsForPairWindowImpl(
    KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
    const double env_influence_distance, const double env_min_distance,
    const double self_influence_distance, const double self_min_distance,
    const double cbf_alpha, const bool enable_env_collision,
    const bool enable_self_collision, const int env_pair_start,
    const int env_pair_count, const int self_pair_start,
    const int self_pair_count, const bool reduce_self_rows,
    const std::vector<int> *env_pair_indices,
    const std::vector<int> *self_pair_indices) {
  UpdateWorldTransforms(chain, q);

  PairRowQuery query{chain,
                     q,
                     env_influence_distance,
                     env_min_distance,
                     self_influence_distance,
                     self_min_distance,
                     cbf_alpha,
                     reduce_self_rows,
                     MakeDistanceRequests(),
                     {},
                     {}};
  query.rows.reserve(robot_records_.size());
  if (enable_env_collision) {
    AppendEnvironmentRows(&query, env_pair_start, env_pair_count,
                          env_pair_indices);
  }
  if (enable_self_collision) {
    AppendSelfRows(&query, self_pair_start, self_pair_count, self_pair_indices);
  }

  auto &rows = query.rows;
  rows.erase(std::remove_if(rows.begin(), rows.end(),
                            [](const RowScratch &row) {
                              return row.gradient.squaredNorm() <= 1e-12;
                            }),
             rows.end());
  return PackRows(rows, chain.num_dof(), query.env_candidate_pairs,
                  query.env_exact_queries, query.self_candidate_pairs,
                  query.self_exact_queries);
}

bool PrimitiveFclCollisionChecker::MayInfluence(
    const GeometryRecord &a, const GeometryRecord &b,
    const double influence_distance) {
  if ((a.world_center - b.world_center).norm() - a.bounding_radius -
          b.bounding_radius >=
      influence_distance) {
    return false;
  }
  return a.object->getAABB().distance(b.object->getAABB()) <
         influence_distance;
}

void PrimitiveFclCollisionChecker::AppendEnvironmentRows(
    PairRowQuery *query, const int env_pair_start, const int env_pair_count,
    const std::vector<int> *env_pair_indices) {
  const int env_total = EnvironmentPairCount();
  const int env_pairs_to_check =
      env_pair_indices ? static_cast<int>(env_pair_indices->size())
                       : std::min(std::max(env_pair_count, 0), env_total);
  if (env_pairs_to_check <= 0 || obstacle_count() <= 0) {
    return;
  }
  for (int offset = 0; offset < env_pairs_to_check; ++offset) {
    int flat_index = env_pair_indices
        ? (*env_pair_indices)[offset]
        : static_cast<int>(
              (static_cast<std::int64_t>(env_pair_start) + offset) % env_total);
    if (flat_index < 0) {
      flat_index += env_total;
    }
    AppendEnvironmentRow(query, flat_index / obstacle_count(),
                         flat_index % obstacle_count());
  }
}

void PrimitiveFclCollisionChecker::AppendEnvironmentRow(
    PairRowQuery *query, const int robot_index, const int obstacle_index) {
  const auto &robot = robot_records_[robot_index];
  const auto &obstacle = obstacle_records_[obstacle_index];
  ++query->env_candidate_pairs;
  if (!MayInfluence(robot, obstacle, query->env_influence_distance)) {
    return;
  }
  ++query->env_exact_queries;
  PairWitness witness;
  if (!QueryPairWitness(*robot.object, robot.world_center, *obstacle.object,
                        obstacle.world_center, query->requests,
                        query->env_influence_distance, &witness)) {
    return;
  }
  const Eigen::MatrixXd point_jacobian = PositionJacobianForGeometry(
      query->chain, query->q, robot_index, witness.point_a);

  RowScratch row;
  row.distance = witness.distance;
  row.gradient = point_jacobian.transpose() * witness.normal;
  row.d_min = EnvironmentMinDistance(robot.source_link_index, query->env_min_distance);
  row.alpha = query->cbf_alpha;
  row.robot_index = robot_index;
  row.obstacle_index = obstacle_index;
  row.robot_link_index = robot.link_index;
  row.obstacle_link_index = -1;
  row.robot_source_link_index = robot.source_link_index;
  row.obstacle_source_link_index = obstacle.source_link_index;
  row.is_self_collision = 0;
  row.robot_point = witness.point_a;
  row.obstacle_point = witness.point_b;
  query->rows.push_back(std::move(row));
}

void PrimitiveFclCollisionChecker::AppendSelfRows(
    PairRowQuery *query, const int self_pair_start, const int self_pair_count,
    const std::vector<int> *self_pair_indices) {
  for (const auto &[index_a, index_b] :
       SelfPairKeys(self_pair_start, self_pair_count, self_pair_indices)) {
    AppendSelfRow(query, index_a, index_b);
  }
  for (auto &entry : query->best_self_rows) {
    query->rows.push_back(std::move(entry.second));
  }
}

void PrimitiveFclCollisionChecker::AppendSelfRow(PairRowQuery *query,
                                                 const int index_a,
                                                 const int index_b) {
  const auto &record_a = robot_records_[index_a];
  const auto &record_b = robot_records_[index_b];
  ++query->self_candidate_pairs;
  if (!MayInfluence(record_a, record_b, query->self_influence_distance)) {
    return;
  }
  ++query->self_exact_queries;
  PairWitness witness;
  if (!QueryPairWitness(*record_a.object, record_a.world_center,
                        *record_b.object, record_b.world_center,
                        query->requests, query->self_influence_distance,
                        &witness)) {
    return;
  }
  const Eigen::MatrixXd jacobian_a = PositionJacobianForGeometry(
      query->chain, query->q, index_a, witness.point_a);
  const Eigen::MatrixXd jacobian_b = PositionJacobianForGeometry(
      query->chain, query->q, index_b, witness.point_b);

  RowScratch row;
  row.distance = witness.distance;
  row.gradient = jacobian_a.transpose() * witness.normal -
                 jacobian_b.transpose() * witness.normal;
  row.d_min = query->self_min_distance;
  row.alpha = query->cbf_alpha;
  row.robot_index = index_a;
  row.obstacle_index = index_b;
  row.robot_link_index = record_a.link_index;
  row.obstacle_link_index = record_b.link_index;
  row.robot_source_link_index = record_a.source_link_index;
  row.obstacle_source_link_index = record_b.source_link_index;
  row.is_self_collision = 1;
  row.robot_point = witness.point_a;
  row.obstacle_point = witness.point_b;

  // Filter before reduction: an uncontrollable nearest geometry must not
  // hide a farther viable row for the same source pair. Both APIs agree.
  if (row.gradient.squaredNorm() <= 1e-12) {
    return;
  }
  if (!query->reduce_self_rows) {
    query->rows.push_back(std::move(row));
    return;
  }
  KeepClosestRowPerSourcePair(std::move(row), &query->best_self_rows);
}

std::vector<std::pair<int, int>> PrimitiveFclCollisionChecker::SelfPairKeys(
    const int self_pair_start, const int self_pair_count,
    const std::vector<int> *self_pair_indices) const {
  if (!self_pair_indices) {
    return SelfPairGeometryKeysForWindow(self_pair_start, self_pair_count);
  }
  EnsureSelfPairSchedule();
  std::vector<std::pair<int, int>> keys;
  keys.reserve(self_pair_indices->size());
  for (const int index : *self_pair_indices) {
    keys.push_back(self_pair_schedule_[index]);
  }
  return keys;
}

} // namespace policy_execution_guardrails::intel_peg
