// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/multiview_object_hypothesis.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace semantic_vision
{
namespace
{

const double kAxisTolerance = 1.0e-12;
const double kMedianTolerance = 1.0e-10;
const std::size_t kMaximumMedianIterations = 256U;

bool finite(const cv::Vec3d & value)
{
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}

bool identity_less(const MultiviewSurfletIdentity & first, const MultiviewSurfletIdentity & second)
{
  if (first.cohort_id != second.cohort_id) {
    return first.cohort_id < second.cohort_id;
  }
  if (first.camera_id != second.camera_id) {
    return first.camera_id < second.camera_id;
  }
  return first.observation_id < second.observation_id;
}

cv::Vec3d column(const cv::Matx33d & matrix, int index)
{
  return cv::Vec3d(matrix(0, index), matrix(1, index), matrix(2, index));
}

void set_column(cv::Matx33d & matrix, int index, const cv::Vec3d & value)
{
  matrix(0, index) = value[0];
  matrix(1, index) = value[1];
  matrix(2, index) = value[2];
}

cv::Vec4d rotation_quaternion(const cv::Matx33d & rotation)
{
  cv::Vec4d quaternion;
  const double trace = rotation(0, 0) + rotation(1, 1) + rotation(2, 2);
  if (trace > 0.0) {
    const double scale = 2.0 * std::sqrt(trace + 1.0);
    quaternion = cv::Vec4d(
      (rotation(2, 1) - rotation(1, 2)) / scale, (rotation(0, 2) - rotation(2, 0)) / scale,
      (rotation(1, 0) - rotation(0, 1)) / scale, 0.25 * scale);
  } else if (rotation(0, 0) >= rotation(1, 1) && rotation(0, 0) >= rotation(2, 2)) {
    const double scale =
      2.0 * std::sqrt(std::max(0.0, 1.0 + rotation(0, 0) - rotation(1, 1) - rotation(2, 2)));
    quaternion = cv::Vec4d(
      0.25 * scale, (rotation(0, 1) + rotation(1, 0)) / scale,
      (rotation(0, 2) + rotation(2, 0)) / scale, (rotation(2, 1) - rotation(1, 2)) / scale);
  } else if (rotation(1, 1) >= rotation(2, 2)) {
    const double scale =
      2.0 * std::sqrt(std::max(0.0, 1.0 + rotation(1, 1) - rotation(0, 0) - rotation(2, 2)));
    quaternion = cv::Vec4d(
      (rotation(0, 1) + rotation(1, 0)) / scale, 0.25 * scale,
      (rotation(1, 2) + rotation(2, 1)) / scale, (rotation(0, 2) - rotation(2, 0)) / scale);
  } else {
    const double scale =
      2.0 * std::sqrt(std::max(0.0, 1.0 + rotation(2, 2) - rotation(0, 0) - rotation(1, 1)));
    quaternion = cv::Vec4d(
      (rotation(0, 2) + rotation(2, 0)) / scale, (rotation(1, 2) + rotation(2, 1)) / scale,
      0.25 * scale, (rotation(1, 0) - rotation(0, 1)) / scale);
  }
  const double magnitude = cv::norm(quaternion);
  if (!(magnitude > 0.0) || !std::isfinite(magnitude)) {
    return cv::Vec4d(0.0, 0.0, 0.0, 1.0);
  }
  quaternion *= 1.0 / magnitude;
  if (quaternion[3] < 0.0) {
    quaternion *= -1.0;
  }
  return quaternion;
}

struct Observation
{
  std::size_t member_index = 0U;
  const BaseFrameSemanticSurflet * surflet = nullptr;
};

bool observation_less(const Observation & first, const Observation & second)
{
  if (identity_less(first.surflet->identity, second.surflet->identity)) {
    return true;
  }
  if (identity_less(second.surflet->identity, first.surflet->identity)) {
    return false;
  }
  return first.member_index < second.member_index;
}

cv::Vec3d camera_balanced_centroid(const std::vector<Observation> & observations)
{
  cv::Vec3d centroid(0.0, 0.0, 0.0);
  for (const Observation & observation : observations) {
    cv::Vec3d member_centroid(0.0, 0.0, 0.0);
    for (const SurfletPointSample & sample : observation.surflet->accepted_points) {
      member_centroid += sample.position;
    }
    member_centroid *= 1.0 / static_cast<double>(observation.surflet->accepted_points.size());
    centroid += member_centroid;
  }
  return centroid * (1.0 / static_cast<double>(observations.size()));
}

cv::Matx33d camera_balanced_covariance(
  const std::vector<Observation> & observations, const cv::Vec3d & centroid)
{
  cv::Matx33d covariance = cv::Matx33d::zeros();
  const double observation_weight = 1.0 / static_cast<double>(observations.size());
  for (const Observation & observation : observations) {
    const double point_weight =
      observation_weight / static_cast<double>(observation.surflet->accepted_points.size());
    for (const SurfletPointSample & sample : observation.surflet->accepted_points) {
      const cv::Vec3d delta = sample.position - centroid;
      covariance += point_weight * cv::Matx33d(
                                     delta[0] * delta[0], delta[0] * delta[1], delta[0] * delta[2],
                                     delta[1] * delta[0], delta[1] * delta[1], delta[1] * delta[2],
                                     delta[2] * delta[0], delta[2] * delta[1], delta[2] * delta[2]);
    }
  }
  return covariance;
}

void weighted_geometric_median(
  const std::vector<Observation> & observations, const cv::Vec3d & initial,
  MultiviewObjectHypothesis & output)
{
  cv::Vec3d current = initial;
  const double observation_weight = 1.0 / static_cast<double>(observations.size());

  for (std::size_t iteration = 0U; iteration < kMaximumMedianIterations; ++iteration) {
    cv::Vec3d numerator(0.0, 0.0, 0.0);
    cv::Vec3d residual(0.0, 0.0, 0.0);
    double denominator = 0.0;
    double coincident_weight = 0.0;
    for (const Observation & observation : observations) {
      const double point_weight =
        observation_weight / static_cast<double>(observation.surflet->accepted_points.size());
      for (const SurfletPointSample & sample : observation.surflet->accepted_points) {
        const cv::Vec3d delta = sample.position - current;
        const double distance = cv::norm(delta);
        if (distance <= kAxisTolerance) {
          coincident_weight += point_weight;
        } else {
          numerator += (point_weight / distance) * sample.position;
          denominator += point_weight / distance;
          residual += (point_weight / distance) * delta;
        }
      }
    }

    cv::Vec3d next = current;
    const double residual_norm = cv::norm(residual);
    if (denominator > 0.0) {
      const cv::Vec3d weiszfeld = numerator * (1.0 / denominator);
      if (coincident_weight <= 0.0) {
        next = weiszfeld;
      } else if (residual_norm > coincident_weight) {
        const double blend = coincident_weight / residual_norm;
        next = blend * current + (1.0 - blend) * weiszfeld;
      }
    }

    output.weighted_geometric_median_iterations = iteration + 1U;
    if (cv::norm(next - current) <= kMedianTolerance) {
      output.weighted_geometric_median = next;
      output.weighted_geometric_median_converged = true;
      return;
    }
    current = next;
  }
  output.weighted_geometric_median = current;
}

bool score_greater(const std::array<double, 3> & first, const std::array<double, 3> & second)
{
  for (std::size_t index = 0U; index < first.size(); ++index) {
    if (first[index] > second[index] + kAxisTolerance) {
      return true;
    }
    if (first[index] < second[index] - kAxisTolerance) {
      return false;
    }
  }
  return false;
}

cv::Matx33d canonical_principal_frame(const cv::Matx33d & eigenvectors)
{
  const std::array<std::array<int, 3>, 6> permutations{{
    {{0, 1, 2}},
    {{0, 2, 1}},
    {{1, 0, 2}},
    {{1, 2, 0}},
    {{2, 0, 1}},
    {{2, 1, 0}},
  }};
  cv::Matx33d best = cv::Matx33d::eye();
  std::array<double, 3> best_score{{
    -std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity(),
  }};

  for (const std::array<int, 3> & permutation : permutations) {
    for (int x_sign = -1; x_sign <= 1; x_sign += 2) {
      for (int y_sign = -1; y_sign <= 1; y_sign += 2) {
        for (int z_sign = -1; z_sign <= 1; z_sign += 2) {
          cv::Matx33d candidate;
          set_column(
            candidate, 0, static_cast<double>(x_sign) * column(eigenvectors, permutation[0]));
          set_column(
            candidate, 1, static_cast<double>(y_sign) * column(eigenvectors, permutation[1]));
          set_column(
            candidate, 2, static_cast<double>(z_sign) * column(eigenvectors, permutation[2]));
          if (cv::determinant(candidate) < 0.0) {
            continue;
          }
          const std::array<double, 3> score{{candidate(2, 2), candidate(0, 0), candidate(1, 1)}};
          if (score_greater(score, best_score)) {
            best = candidate;
            best_score = score;
          }
        }
      }
    }
  }
  return best;
}

cv::Matx33d base_aligned_frame(
  const cv::Matx33d & sorted_eigenvectors, const cv::Vec3d & eigenvalues)
{
  cv::Vec3d x_axis(1.0, 0.0, 0.0);
  for (int index = 0; index < 3; ++index) {
    if (eigenvalues[index] <= kAxisTolerance) {
      continue;
    }
    cv::Vec3d horizontal = column(sorted_eigenvectors, index);
    horizontal[2] = 0.0;
    const double horizontal_norm = cv::norm(horizontal);
    if (horizontal_norm > kAxisTolerance) {
      x_axis = horizontal * (1.0 / horizontal_norm);
      if (x_axis[0] < 0.0 || (std::abs(x_axis[0]) <= kAxisTolerance && x_axis[1] < 0.0)) {
        x_axis *= -1.0;
      }
      break;
    }
  }
  const cv::Vec3d z_axis(0.0, 0.0, 1.0);
  const cv::Vec3d y_axis = z_axis.cross(x_axis);
  cv::Matx33d frame;
  set_column(frame, 0, x_axis);
  set_column(frame, 1, y_axis);
  set_column(frame, 2, z_axis);
  return frame;
}

void compute_obb(MultiviewObjectHypothesis & output)
{
  const double infinity = std::numeric_limits<double>::infinity();
  cv::Vec3d minimum(infinity, infinity, infinity);
  cv::Vec3d maximum(-infinity, -infinity, -infinity);
  const cv::Matx33d inverse = output.visible_surface_principal_frame.t();
  for (const MultiviewHypothesisPoint & point : output.pooled_points) {
    const cv::Vec3d local = inverse * point.sample.position;
    for (int axis = 0; axis < 3; ++axis) {
      minimum[axis] = std::min(minimum[axis], local[axis]);
      maximum[axis] = std::max(maximum[axis], local[axis]);
    }
  }
  const cv::Vec3d local_center = 0.5 * (minimum + maximum);
  output.pca_obb.pose.position = output.visible_surface_principal_frame * local_center;
  output.pca_obb.pose.orientation = rotation_quaternion(output.visible_surface_principal_frame);
  output.pca_obb.size = maximum - minimum;
}

}  // namespace

Status build_multiview_object_hypothesis(
  const std::vector<BaseFrameSemanticSurflet> & surflets,
  const std::vector<std::size_t> & sorted_member_indices, std::uint64_t hypothesis_hash,
  const std::string & hypothesis_label, bool association_ambiguous, bool identity_unresolved,
  MultiviewObjectHypothesis & output)
{
  output = MultiviewObjectHypothesis();
  if (sorted_member_indices.empty()) {
    return Status::error(
      StatusCode::kInvalidArgument, "object hypothesis requires at least one member");
  }
  if (
    !std::is_sorted(sorted_member_indices.begin(), sorted_member_indices.end()) ||
    std::adjacent_find(sorted_member_indices.begin(), sorted_member_indices.end()) !=
      sorted_member_indices.end()) {
    return Status::error(
      StatusCode::kInvalidArgument, "object hypothesis member indices must be strictly sorted");
  }
  if (sorted_member_indices.back() >= surflets.size()) {
    return Status::error(
      StatusCode::kInvalidArgument, "object hypothesis member index is out of range");
  }

  const int class_id = surflets[sorted_member_indices.front()].class_id;
  std::vector<Observation> observations;
  for (const std::size_t member_index : sorted_member_indices) {
    if (member_index >= surflets.size()) {
      return Status::error(
        StatusCode::kInvalidArgument, "object hypothesis member index is out of range");
    }
    const BaseFrameSemanticSurflet & surflet = surflets[member_index];
    if (!surflet.geometry_valid) {
      return Status::error(
        StatusCode::kInvalidArgument, "object hypothesis member geometry is invalid");
    }
    if (surflet.class_id != class_id) {
      return Status::error(
        StatusCode::kInvalidArgument, "object hypothesis members must have one semantic class");
    }
    for (const SurfletPointSample & sample : surflet.accepted_points) {
      if (!finite(sample.position)) {
        return Status::error(
          StatusCode::kInvalidArgument, "object hypothesis member contains a non-finite point");
      }
    }
    if (!surflet.accepted_points.empty()) {
      observations.push_back(Observation{member_index, &surflet});
    }
  }

  output.member_indices = sorted_member_indices;
  output.class_id = class_id;
  output.class_name = surflets[sorted_member_indices.front()].class_name;
  output.hypothesis_hash = hypothesis_hash;
  output.hypothesis_label = hypothesis_label;
  output.association_ambiguous = association_ambiguous;
  output.identity_unresolved = identity_unresolved;

  const double infinity = std::numeric_limits<double>::infinity();
  output.exact_aabb.minimum = cv::Vec3d(infinity, infinity, infinity);
  output.exact_aabb.maximum = cv::Vec3d(-infinity, -infinity, -infinity);
  for (const std::size_t member_index : sorted_member_indices) {
    const BaseFrameSemanticSurflet & surflet = surflets[member_index];
    output.member_identities.push_back(surflet.identity);
    output.contributions.push_back(MultiviewHypothesisContribution{
      member_index, surflet.identity, surflet.accepted_points.size()});
    for (const SurfletPointSample & sample : surflet.accepted_points) {
      output.pooled_points.push_back(
        MultiviewHypothesisPoint{member_index, surflet.identity, sample});
      for (int axis = 0; axis < 3; ++axis) {
        output.exact_aabb.minimum[axis] =
          std::min(output.exact_aabb.minimum[axis], sample.position[axis]);
        output.exact_aabb.maximum[axis] =
          std::max(output.exact_aabb.maximum[axis], sample.position[axis]);
      }
    }
  }
  std::sort(output.member_identities.begin(), output.member_identities.end(), identity_less);

  if (observations.empty()) {
    output.exact_aabb = AxisAlignedBox3d();
    output.state =
      association_ambiguous
        ? MultiviewObjectHypothesisState::AMBIGUOUS_ASSOCIATION
        : (identity_unresolved ? MultiviewObjectHypothesisState::IDENTITY_UNRESOLVED
                               : MultiviewObjectHypothesisState::INSUFFICIENT_GEOMETRY);
    return Status::ok();
  }

  std::sort(observations.begin(), observations.end(), observation_less);
  output.geometry_valid = true;
  output.arithmetic_centroid = camera_balanced_centroid(observations);
  weighted_geometric_median(observations, output.arithmetic_centroid, output);
  output.camera_balanced_covariance =
    camera_balanced_covariance(observations, output.arithmetic_centroid);

  cv::Mat eigenvalues;
  cv::Mat eigenvectors;
  if (!cv::eigen(cv::Mat(output.camera_balanced_covariance), eigenvalues, eigenvectors)) {
    return Status::error(
      StatusCode::kInternalError, "object hypothesis covariance eigendecomposition failed");
  }
  cv::Matx33d sorted_eigenvectors;
  for (int index = 0; index < 3; ++index) {
    output.covariance_eigenvalues[index] = std::max(0.0, eigenvalues.at<double>(index, 0));
    set_column(
      sorted_eigenvectors, index,
      cv::Vec3d(
        eigenvectors.at<double>(index, 0), eigenvectors.at<double>(index, 1),
        eigenvectors.at<double>(index, 2)));
  }

  const double eigenvalue_tolerance =
    std::max(kAxisTolerance, output.covariance_eigenvalues[0] * 1.0e-9);
  int rank = 0;
  for (int index = 0; index < 3; ++index) {
    if (output.covariance_eigenvalues[index] > eigenvalue_tolerance) {
      ++rank;
    }
  }
  output.covariance_valid = rank > 0;
  output.geometry_degenerate = rank < 3;
  output.visible_surface_principal_frame =
    rank > 0 ? canonical_principal_frame(sorted_eigenvectors) : cv::Matx33d::eye();
  output.principal_frame_valid = rank > 0;
  output.base_aligned_object_frame =
    base_aligned_frame(sorted_eigenvectors, output.covariance_eigenvalues);
  output.base_aligned_frame_valid = true;
  output.canonical_fallback_used = rank < 2;
  compute_obb(output);

  MultiviewObjectHypothesisState geometry_state;
  if (output.pooled_points.size() < 3U || rank == 0) {
    geometry_state = MultiviewObjectHypothesisState::INSUFFICIENT_GEOMETRY;
  } else if (rank == 1) {
    geometry_state = MultiviewObjectHypothesisState::CANONICAL_FALLBACK;
  } else if (rank == 2) {
    geometry_state = MultiviewObjectHypothesisState::VALID_PARTIAL;
  } else {
    geometry_state = MultiviewObjectHypothesisState::VALID_MEASURED;
  }
  output.state = association_ambiguous
                   ? MultiviewObjectHypothesisState::AMBIGUOUS_ASSOCIATION
                   : (identity_unresolved ? MultiviewObjectHypothesisState::IDENTITY_UNRESOLVED
                                          : geometry_state);
  return Status::ok();
}

}  // namespace semantic_vision
