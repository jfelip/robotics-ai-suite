// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "policy_execution_guardrails/intel_peg/kinematic_chain.hpp"

#include <Eigen/Core>

#include <cstdint>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace fcl {
template <typename S> class CollisionGeometry;
template <typename S> class CollisionObject;
} // namespace fcl

namespace policy_execution_guardrails::intel_peg {

enum class FclGeometryType {
  kSphere = 1,
  kBox = 2,
  kCylinder = 3,
  kCapsule = 4,
  kMesh = 5,
};

struct CollisionSourceLink {
  std::string name;
  int parent_index{-1};
  int rigid_group{-1};
};

struct FclCollisionRows {
  Eigen::VectorXd distances;
  Eigen::MatrixXd gradients;
  Eigen::VectorXd d_min;
  Eigen::VectorXd alpha;
  Eigen::VectorXi robot_indices;
  Eigen::VectorXi obstacle_indices;
  Eigen::VectorXi robot_link_indices;
  Eigen::VectorXi obstacle_link_indices;
  Eigen::VectorXi is_self_collision;
  Eigen::VectorXi row_ages;
  Eigen::MatrixXd robot_points;
  Eigen::MatrixXd obstacle_points;
  int env_candidate_pairs{0};
  int env_exact_queries{0};
  int self_candidate_pairs{0};
  int self_exact_queries{0};
  // The ESDF rows are the last esdf_count entries of a merged set.
  int esdf_count{0};
  std::uint64_t source_generation{0u};
  // Separate from kinematic anchors and geometry (or packed ESDF) indices.
  Eigen::VectorXi robot_source_link_indices;
  Eigen::VectorXi obstacle_source_link_indices;
};

struct RobotCollisionSphere {
  int link_index{-1};
  Eigen::Vector3d local_center{Eigen::Vector3d::Zero()};
  Eigen::Vector3d world_center{Eigen::Vector3d::Zero()};
  double radius{0.0};
  int source_link_index{-1};
};

struct RobotCollisionVertex {
  int geometry_index{-1};
  int vertex_index{-1};
  int link_index{-1};
  Eigen::Vector3d world_point{Eigen::Vector3d::Zero()};
  int source_link_index{-1};
};

class PrimitiveFclCollisionChecker {
public:
  PrimitiveFclCollisionChecker();
  ~PrimitiveFclCollisionChecker();

  // Configure one rooted source tree before registering any geometry. The
  // table remains frozen after clear; geometry counts remain registration
  // metadata and may be read before assigning a robot geometry's source.
  void ConfigureSourceLinks(const std::vector<CollisionSourceLink> &links);
  // Environment rows of the listed robot source links use min_distance instead of the
  // shared environment minimum. A non-positive distance removes the override. Call after
  // ConfigureSourceLinks; rows built afterwards pick it up.
  void SetEnvironmentMinDistanceOverride(const std::vector<int> &source_link_indices,
                                         double min_distance);
  const std::vector<CollisionSourceLink> &source_links() const {
    return source_links_;
  }
  void SetRobotGeometrySource(int geometry_index, int source_link_index);
  // Runtime obstacles may retain -1 without calling this setter.
  void SetObstacleGeometrySource(int obstacle_index, int source_link_index);
  void SetDisabledSelfCollisionSourcePairs(
      const std::vector<std::pair<int, int>> &pairs);
  void SetEsdfExcludedSourceLinkIndices(const std::vector<int> &link_indices);
  void SetEsdfPrioritySourceLinkIndices(const std::vector<int> &link_indices);
  // Whether the ESDF witnesses of this source link keep reserved slots under the cap.
  bool IsEsdfPrioritySourceLink(int source_link_index) const;

  int robot_geometry_count() const;
  int obstacle_count() const;
  int EnvironmentPairCount() const;
  int SelfPairCount() const;
  // Geometry/filter changes invalidate topology; attachment motion does not.
  std::uint64_t topology_revision() const { return topology_revision_; }
  // Only UpdateRobotAttachment advances pose revisions. The legacy local
  // transform setter deliberately retains normal cache periods/windows.
  std::uint64_t pose_revision() const { return pose_revision_; }
  std::vector<std::uint64_t> robot_pose_revisions() const;
  std::vector<RobotCollisionSphere> RobotCollisionSpheres(
      KinematicChain &chain,
      const Eigen::Ref<const Eigen::VectorXd> &q);
    std::vector<RobotCollisionVertex> RobotCollisionMeshVertices(
        KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
        int max_vertices = 0, int lower_priority_offset = 0);
  std::vector<std::pair<int, int>>
  SelfPairLinkKeysForWindow(int self_pair_start, int self_pair_count) const;
  // Ordered geometry indices (first < second), in eligible schedule order.
  // Starts wrap cyclically; counts clamp to [0, SelfPairCount()].
  std::vector<std::pair<int, int>>
  SelfPairGeometryKeysForWindow(int self_pair_start, int self_pair_count) const;
  // Unique eligible schedule indices touching any supplied robot geometry.
  std::vector<int> SelfPairIndicesForGeometries(
      const std::vector<int> &geometry_indices) const;

  Eigen::MatrixXd PositionJacobianForGeometry(
      KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
      int geometry_index,
      const Eigen::Ref<const Eigen::Vector3d> &point_world);

  void ClearRobotGeometries();
  void ClearObstacles();
  void SetDisabledSelfCollisionLinkPairs(
      const std::vector<std::pair<int, int>> &pairs);
  void SetEsdfExcludedLinkIndices(const std::vector<int> &link_indices);

  void
  AddRobotPrimitive(int link_index, int geometry_type,
                    const Eigen::Ref<const Eigen::Matrix4d> &local_transform,
                    const Eigen::Ref<const Eigen::Vector3d> &size,
                    double radius, double length);
  void AddRobotMesh(int link_index,
                    const Eigen::Ref<const Eigen::Matrix4d> &local_transform,
                    const Eigen::Ref<const Eigen::MatrixXd> &vertices,
                    const Eigen::Ref<const Eigen::MatrixXi> &faces);
  void UpdateRobotLocalTransform(
      int geometry_index,
      const Eigen::Ref<const Eigen::Matrix4d> &local_transform);
  // Jacobians are additional to the anchor, expressed in anchor coordinates.
  // Validate finite 3 x n inputs before mutation; n is checked against the
  // chain DOF on query. Exact repeats are no-ops; sub-tolerance updates are
  // stored but do not advance the pose revision used for cache invalidation.
  void UpdateRobotAttachment(
      int geometry_index,
      const Eigen::Ref<const Eigen::Matrix4d> &local_transform,
      const Eigen::Ref<const Eigen::MatrixXd> &origin_jacobian,
      const Eigen::Ref<const Eigen::MatrixXd> &angular_jacobian);
  void AddObstaclePrimitive(int geometry_type,
                            const Eigen::Ref<const Eigen::VectorXd> &pose_xyzw,
                            const Eigen::Ref<const Eigen::Vector3d> &size,
                            double radius, double length);
  void AddObstacleMesh(const Eigen::Ref<const Eigen::Matrix4d> &world_transform,
                       const Eigen::Ref<const Eigen::MatrixXd> &vertices,
                       const Eigen::Ref<const Eigen::MatrixXi> &faces);
  void RemoveObstacle(int obstacle_index);
  void SetObstaclePose(int obstacle_index,
                       const Eigen::Ref<const Eigen::VectorXd> &pose_xyzw);
  Eigen::Matrix4d ObstacleTransform(int obstacle_index) const;

  FclCollisionRows
  ComputeRows(KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
              double env_influence_distance, double env_min_distance,
              double self_influence_distance, double self_min_distance,
              double cbf_alpha, bool enable_env_collision,
              bool enable_self_collision);

  FclCollisionRows ComputeRowsForPairWindow(
      KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
      double env_influence_distance, double env_min_distance,
      double self_influence_distance, double self_min_distance,
      double cbf_alpha, bool enable_env_collision, bool enable_self_collision,
      int env_pair_start, int env_pair_count, int self_pair_start,
      int self_pair_count);

  // Native cache API: keep every viable geometry row instead of reducing self
  // rows to one minimum per source pair (anchor pair in legacy mode).
  // Bound query signatures stay unchanged.
  FclCollisionRows ComputeGeometryRowsForPairWindow(
      KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
      double env_influence_distance, double env_min_distance,
      double self_influence_distance, double self_min_distance,
      double cbf_alpha, bool enable_env_collision, bool enable_self_collision,
      int env_pair_start, int env_pair_count, int self_pair_start,
      int self_pair_count);

  // Environment indices are geometry * obstacle_count + obstacle; self
  // indices address the eligible schedule. Invalid indices throw; duplicates
  // are queried once. Keep geometry rows, including same-link-pair siblings.
  FclCollisionRows ComputeGeometryRowsForPairIndices(
      KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
      double env_influence_distance, double env_min_distance,
      double self_influence_distance, double self_min_distance,
      double cbf_alpha, const std::vector<int> &env_pair_indices,
      const std::vector<int> &self_pair_indices);

private:
  struct GeometryRecord;
  // Per-call query inputs, scratch rows and counters; defined in the source.
  struct PairRowQuery;

  void ValidateSourceLinkIndex(int source_link_index) const;
  void ValidateRobotSources() const;
  bool SourcesAreAdjacent(int source_a, int source_b) const;
  void EnsureSelfPairSchedule() const;
  FclCollisionRows ComputeRowsForPairWindowImpl(
      KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
      double env_influence_distance, double env_min_distance,
      double self_influence_distance, double self_min_distance,
      double cbf_alpha, bool enable_env_collision, bool enable_self_collision,
      int env_pair_start, int env_pair_count, int self_pair_start,
      int self_pair_count, bool reduce_self_rows,
      const std::vector<int> *env_pair_indices = nullptr,
      const std::vector<int> *self_pair_indices = nullptr);
  static bool MayInfluence(const GeometryRecord &a, const GeometryRecord &b,
                           double influence_distance);
  void AppendEnvironmentRows(PairRowQuery *query, int env_pair_start,
                             int env_pair_count,
                             const std::vector<int> *env_pair_indices);
  void AppendEnvironmentRow(PairRowQuery *query, int robot_index,
                            int obstacle_index);
  void AppendSelfRows(PairRowQuery *query, int self_pair_start,
                      int self_pair_count,
                      const std::vector<int> *self_pair_indices);
  void AppendSelfRow(PairRowQuery *query, int index_a, int index_b);
  std::vector<std::pair<int, int>>
  SelfPairKeys(int self_pair_start, int self_pair_count,
               const std::vector<int> *self_pair_indices) const;

  void UpdateWorldTransforms(KinematicChain &chain,
                             const Eigen::Ref<const Eigen::VectorXd> &q);

  void AddRecord(std::vector<GeometryRecord> *records, int link_index,
                 std::shared_ptr<fcl::CollisionGeometry<double>> geometry,
                 const Eigen::Matrix4d &local_transform,
                 const Eigen::Vector3d &local_center, double bounding_radius);
  static std::shared_ptr<fcl::CollisionGeometry<double>>
  MakePrimitiveGeometry(int geometry_type, const Eigen::Vector3d &size,
                        double radius, double length);
  static std::shared_ptr<fcl::CollisionGeometry<double>>
  MakeMeshGeometry(const Eigen::Ref<const Eigen::MatrixXd> &vertices,
                   const Eigen::Ref<const Eigen::MatrixXi> &faces);

  std::vector<GeometryRecord> robot_records_;
  std::vector<GeometryRecord> obstacle_records_;
  std::vector<CollisionSourceLink> source_links_;
  bool source_links_frozen_{false};
  std::set<std::pair<int, int>> disabled_self_collision_source_pairs_;
  std::set<int> esdf_excluded_source_link_indices_;
  std::vector<char> env_min_override_by_source_link_;
  double env_min_override_distance_{0.0};
  double EnvironmentMinDistance(int source_link_index, double default_min) const;
  std::set<int> esdf_priority_source_link_indices_;
  std::set<std::pair<int, int>> disabled_self_collision_link_pairs_;
  // Queries and mutations retain the existing caller-owned synchronization.
  mutable std::vector<std::pair<int, int>> self_pair_schedule_;
  mutable bool self_pair_schedule_dirty_{true};
  std::uint64_t topology_revision_{0u};
  std::uint64_t pose_revision_{0u};
  std::set<int> esdf_excluded_link_indices_;
};

} // namespace policy_execution_guardrails::intel_peg