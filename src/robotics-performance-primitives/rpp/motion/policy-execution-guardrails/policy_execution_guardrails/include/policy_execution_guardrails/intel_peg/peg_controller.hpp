// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "policy_execution_guardrails/intel_peg/cbf_safety_filter.hpp"
#include "policy_execution_guardrails/intel_peg/dense_qp.hpp"
#include "policy_execution_guardrails/intel_peg/double_buffered_esdf.hpp"
#include "policy_execution_guardrails/intel_peg/esdf_collision_rows.hpp"
#include "policy_execution_guardrails/intel_peg/fcl_collision_rows.hpp"
#include "policy_execution_guardrails/intel_peg/kinematic_chain.hpp"

#include <Eigen/Core>

#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace policy_execution_guardrails::intel_peg {

struct PegControllerOptions {
  double dt{0.001};
  double null_space_gain{0.01};
  double joint_limit_gain{0.1};
  double joint_limit_damping_range{0.0};
  double joint_limit_damping_gain{0.0};
  double joint_limit_hard_stop_margin{0.0};
  double qp_null_space_weight{0.02};
  // Weight of the angular rows (rows 3-5) of the primary task relative to the linear rows.
  double primary_orientation_weight{1.0};
  // Largest joint speed of the command (rad/s). Above it the whole command is scaled down,
  // so its direction is kept. Zero disables the limit.
  double joint_speed_limit{0.0};
  // Per-joint weight of the posture pull toward the resting positions. Empty weights every
  // joint 1.0.
  std::vector<double> null_space_joint_weights;
  double qp_regularisation{1e-6};
  std::string primary_solver{"qp"};
  std::string joint_velocity_processing_mode{"twist_round_trip"};
  double dls_damping{1e-3};
  double esdf_influence_distance{0.12};
  double esdf_min_distance{0.05};
  bool safety_filter_enabled{true};
  int collision_update_period{1};
  int collision_refresh_strategy{0};
  int collision_env_pair_budget{0};
  bool collision_self_round_robin{false};
  int collision_self_pair_budget{0};
  int collision_max_row_age{0};
  int esdf_max_witnesses{16};
  int esdf_priority_witnesses_per_link{0};
  int esdf_vertex_query_budget{256};
  int esdf_min_persistence_generations{2};
  int esdf_max_cache_age_generations{20};
  int esdf_max_cache_age_steps{20};
  int esdf_empty_clear_samples{2};
  bool enable_joint_position_limits{true};
  bool enable_joint_velocity_limits{true};
  bool enable_acceleration_limits{true};
  bool enable_jerk_limits{true};
  bool collision_velocity_modulation_enabled{true};
  double collision_velocity_joint_speed_scale{0.2};
  double collision_velocity_reaction_time{0.2};
  double collision_velocity_braking_acceleration{1.0};
  double collision_velocity_min_distance_time{0.05};
  double collision_velocity_max_influence_distance{0.2};
  double collision_velocity_max_min_distance{0.06};
  int collision_velocity_search_bands{3};
};

struct PegSolveResult {
  Eigen::VectorXd velocity;
  Eigen::VectorXd nominal_velocity;
  Eigen::VectorXd task_twist;
  std::string status;
  std::string cbf_status;
  bool primary_converged{false};
  bool cbf_converged{false};
  bool clearance_violation{false};
  bool escape_velocity_valid{false};
  int active_constraints{0};
  double min_collision_distance{std::numeric_limits<double>::infinity()};
  double min_clearance_margin{std::numeric_limits<double>::infinity()};
  double min_env_distance{std::numeric_limits<double>::infinity()};
  double min_self_distance{std::numeric_limits<double>::infinity()};
  double min_esdf_distance{std::numeric_limits<double>::infinity()};
  int env_candidate_pairs{0};
  int env_exact_queries{0};
  int self_candidate_pairs{0};
  int self_exact_queries{0};
  bool collision_rows_refreshed{false};
  int env_pairs_refreshed{0};
  int self_pairs_refreshed{0};
  int max_collision_row_age{0};
  int collision_max_row_age{0};
  int cached_collision_rows{0};
  int rows_dropped_for_age{0};
  int esdf_rows_filtered_for_persistence{0};
  int forced_age_refreshes{0};
  bool collision_refresh_cycle_complete{false};
};

class PegController {
public:
  PegController(
      const Eigen::Ref<const Eigen::VectorXd> &q_min,
      const Eigen::Ref<const Eigen::VectorXd> &q_max,
      const Eigen::Ref<const Eigen::VectorXd> &v_max,
      const Eigen::Ref<const Eigen::VectorXd> &q_mid,
      const Eigen::Ref<const Eigen::VectorXd> &acceleration_limits,
      const Eigen::Ref<const Eigen::VectorXd> &jerk_limits,
      PegControllerOptions options = {},
      DenseQpOptions dense_qp_options = {},
      CbfSafetyFilterOptions cbf_options = {});

  void ResetCollisionCache();
  void ResetAccelerationState();
  void SetEsdfBuffer(std::shared_ptr<DoubleBufferedEsdf> buffer) {
    esdf_buffer_ = std::move(buffer);
  }

  const PegControllerOptions &options() const { return options_; }
  void set_options(PegControllerOptions options);
  const FclCollisionRows &last_rows() const { return cached_rows_; }

  PegSolveResult
  Solve(KinematicChain &chain, PrimitiveFclCollisionChecker &collision_checker,
        const Eigen::Ref<const Eigen::VectorXd> &q,
        const Eigen::Ref<const Eigen::VectorXd> &q_dot,
        const Eigen::Ref<const Eigen::VectorXd> &twist,
        double env_influence_distance, double env_min_distance,
        double self_influence_distance, double self_min_distance,
        double cbf_alpha, bool enable_env_collision,
        bool enable_self_collision);

  PegSolveResult SolveJointVelocityCommand(
      KinematicChain &chain, PrimitiveFclCollisionChecker &collision_checker,
      const Eigen::Ref<const Eigen::VectorXd> &q,
      const Eigen::Ref<const Eigen::VectorXd> &q_dot,
      const Eigen::Ref<const Eigen::VectorXd> &joint_velocity,
      double env_influence_distance, double env_min_distance,
      double self_influence_distance, double self_min_distance,
      double cbf_alpha, bool enable_env_collision,
      bool enable_self_collision);

private:
  // Per-step collision query inputs; defined in the source file.
  struct CollisionQuery;
  // Pair counters accumulated over one step; defined in the source file.
  struct PairQueryTally;
  // Cyclic schedule window [start, start + count) over total pairs.
  struct PairWindow {
    int start{0};
    int count{0};
    int total{0};
  };

  void ValidateVector(const Eigen::Ref<const Eigen::VectorXd> &value,
                      const char *message) const;
  void ResizeWorkspace(int num_dof);
  void ComputeVelocityBounds(const Eigen::Ref<const Eigen::VectorXd> &q,
                             const Eigen::Ref<const Eigen::VectorXd> &q_dot);
  bool SolvePrimaryQp(const Eigen::Ref<const Eigen::MatrixXd> &jacobian,
                      const Eigen::Ref<const Eigen::VectorXd> &twist,
                      const Eigen::Ref<const Eigen::VectorXd> &q);
  PegSolveResult SolveWithNominalVelocity(
      KinematicChain &chain, PrimitiveFclCollisionChecker &collision_checker,
      const Eigen::Ref<const Eigen::VectorXd> &q,
      const Eigen::Ref<const Eigen::VectorXd> &q_dot,
      const Eigen::Ref<const Eigen::VectorXd> &nominal_velocity,
      const Eigen::Ref<const Eigen::VectorXd> &task_twist,
      bool primary_converged, double env_influence_distance,
      double env_min_distance, double self_influence_distance,
      double self_min_distance, double cbf_alpha, bool enable_env_collision,
      bool enable_self_collision);
  void SyncCollisionTopology(
      const PrimitiveFclCollisionChecker &collision_checker);
  void InvalidateMovedGeometryRows(
      const std::vector<std::uint64_t> &pose_revisions);
  CbfSafetyFilterResult FilterVelocity(const FclCollisionRows &rows);
  void FillCollisionDiagnostics(const FclCollisionRows &rows,
                                bool rows_refreshed,
                                PegSolveResult *result) const;
  const FclCollisionRows &RowsForStep(const CollisionQuery &query,
                                      bool *refreshed);
  const FclCollisionRows &RoundRobinRowsForStep(const CollisionQuery &query,
                                                bool *refreshed);
  void SeedRoundRobinCache(const CollisionQuery &query);
  bool RefreshRoundRobinRows(const CollisionQuery &query);
  bool RefreshEnvironmentWindow(const CollisionQuery &query,
                                const PairWindow &window,
                                PairQueryTally *tally);
  bool RefreshSelfWindow(const CollisionQuery &query, const PairWindow &window,
                         PairQueryTally *tally);
  void RefreshAllSelfPairs(const CollisionQuery &query, int self_total,
                           PairQueryTally *tally);
  bool RefreshChangedAttachmentPairs(const CollisionQuery &query,
                                     const PairWindow &env_window,
                                     const PairWindow &self_window,
                                     PairQueryTally *tally);
  std::vector<std::pair<double, int>>
  RankedEnvironmentPairs(int obstacle_count) const;
  std::vector<std::pair<double, std::pair<int, int>>> RankedSelfPairs() const;
  std::vector<int>
  SelectEnvironmentPairs(const PrimitiveFclCollisionChecker &collision_checker,
                         const PairWindow &window) const;
  std::vector<int>
  SelectSelfPairs(const PrimitiveFclCollisionChecker &collision_checker,
                  const PairWindow &window) const;
  std::vector<int> ChangedEnvironmentPairs(const CollisionQuery &query,
                                           const PairWindow &window) const;
  std::vector<int> ChangedSelfPairs(const CollisionQuery &query,
                                    const PairWindow &window) const;
  FclCollisionRows UpdateEsdfRows(const CollisionQuery &query);
  void AdmitEsdfSamples(const FclCollisionRows &samples);
  void StoreEsdfRowsInCache(const FclCollisionRows &rows, int step_index);
  FclCollisionRows PackEsdfRows(int num_dof, int current_step,
                                std::uint64_t current_generation,
                                const PrimitiveFclCollisionChecker &collision_checker);
  void NormalizeOptions();

  struct CollisionPairKey {
    int is_self_collision{0};
    int robot_index{-1};
    int obstacle_index{-1};

    bool operator<(const CollisionPairKey &other) const {
      if (is_self_collision != other.is_self_collision) {
        return is_self_collision < other.is_self_collision;
      }
      if (robot_index != other.robot_index) {
        return robot_index < other.robot_index;
      }
      return obstacle_index < other.obstacle_index;
    }
  };

  struct CachedCollisionRow {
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
    int last_refreshed_step{0};
    std::uint64_t source_generation{0u};
  };

  struct EsdfPersistenceState {
    std::uint64_t last_generation{0u};
    int consecutive_generations{0};
  };

  void StoreRowsInCache(const FclCollisionRows &rows, int step_index);
  FclCollisionRows PackCachedRows(const CollisionQuery &query,
                                  const PairQueryTally &tally);

  int num_dof_{0};
  Eigen::VectorXd q_min_;
  Eigen::VectorXd q_max_;
  Eigen::VectorXd v_max_;
  Eigen::VectorXd q_mid_;
  Eigen::VectorXd acceleration_limits_;
  Eigen::VectorXd jerk_limits_;
  bool has_acceleration_limits_{false};
  bool has_jerk_limits_{false};
  PegControllerOptions options_;
  DenseQpSolver primary_qp_;
  CbfSafetyFilter cbf_filter_;

  Eigen::MatrixXd hessian_;
  Eigen::VectorXd gradient_;
  Eigen::MatrixXd identity_constraints_;
  Eigen::VectorXd velocity_lower_;
  Eigen::VectorXd velocity_upper_;
  Eigen::VectorXd q_dot_ns_;
  Eigen::VectorXd primary_velocity_;
  Eigen::VectorXd previous_acceleration_;
  FclCollisionRows cached_rows_;
  // FCL cache keys use geometry indices, never reduced link-pair identities.
  std::map<CollisionPairKey, CachedCollisionRow> collision_row_cache_;
  std::map<CollisionPairKey, CachedCollisionRow> esdf_row_cache_;
  std::map<CollisionPairKey, EsdfPersistenceState> esdf_persistence_;
  bool has_cached_rows_{false};
  const PrimitiveFclCollisionChecker *last_collision_checker_{nullptr};
  std::uint64_t last_collision_topology_revision_{0u};
  std::uint64_t last_collision_pose_revision_{0u};
  std::vector<std::uint64_t> last_robot_pose_revisions_;
  // Sorted geometry identities changed since the last successful row update.
  std::vector<int> changed_attachment_geometries_;
  int step_index_{0};
  int last_full_refresh_step_{0};
  int env_refresh_cursor_{0};
  int self_refresh_cursor_{0};
  int last_env_pairs_refreshed_{0};
  int last_self_pairs_refreshed_{0};
  int last_max_collision_row_age_{0};
  int last_cached_collision_rows_{0};
  int last_rows_dropped_for_age_{0};
  int last_forced_age_refreshes_{0};
  bool last_collision_refresh_cycle_complete_{false};
  std::shared_ptr<DoubleBufferedEsdf> esdf_buffer_;
  int esdf_vertex_cursor_{0};
  int last_esdf_rows_filtered_for_persistence_{0};
  int esdf_empty_sample_streak_{0};
  std::uint64_t last_esdf_persistence_generation_{0u};
};

} // namespace policy_execution_guardrails::intel_peg