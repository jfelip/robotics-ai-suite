#pragma once

#include "policy_execution_guardrails/intel_peg/double_buffered_esdf.hpp"
#include "policy_execution_guardrails/intel_peg/fcl_collision_rows.hpp"

namespace policy_execution_guardrails::intel_peg {

// Positions in ``identities`` of the witnesses kept under the cap, in increasing order.
// Rows arrive sorted by distance. Each priority identity first keeps up to
// ``priority_per_link`` of its closest rows, then the closest remaining rows fill the cap.
// A cap of zero or less keeps every row.
std::vector<std::size_t> SelectWitnessRows(const std::vector<int> &identities,
                                           const std::vector<bool> &priority,
                                           int max_witnesses, int priority_per_link);

FclCollisionRows ComputeEsdfCollisionRows(
    KinematicChain &chain, const Eigen::Ref<const Eigen::VectorXd> &q,
    PrimitiveFclCollisionChecker &collision_checker,
    const DoubleBufferedEsdf &esdf_buffer, double influence_distance,
    double min_distance, double cbf_alpha, int max_witnesses,
    int vertex_query_budget, int lower_priority_offset,
    int priority_witnesses_per_link);

} // namespace policy_execution_guardrails::intel_peg