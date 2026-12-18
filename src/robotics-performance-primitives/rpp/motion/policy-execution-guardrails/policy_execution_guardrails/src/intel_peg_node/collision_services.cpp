// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cstddef>
#include <exception>
#include <iterator>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "intel_peg_node.hpp"
#include "node_utils.hpp"

namespace policy_execution_guardrails {
namespace {

using intel_peg::FclGeometryType;

struct ObstaclePrimitive {
  std::string name;
  int geometry_type{0};
  Eigen::VectorXd pose{Eigen::VectorXd::Zero(7)};
  Eigen::Vector3d size{Eigen::Vector3d::Zero()};
  double radius{0.0};
  double length{0.0};
};

// Fills the geometry type and the dimensions that the shape type requires.
void ReadObstacleShape(const nlohmann::json &definition, const std::string &type,
                       ObstaclePrimitive *obstacle) {
  if (type == "sphere") {
    obstacle->geometry_type = static_cast<int>(FclGeometryType::kSphere);
    obstacle->radius = definition.at("radius").get<double>();
  } else if (type == "box") {
    obstacle->geometry_type = static_cast<int>(FclGeometryType::kBox);
    const auto half_extents =
        definition.at("half_extents").get<std::vector<double>>();
    if (half_extents.size() != 3) {
      throw std::invalid_argument("half_extents must contain 3 values");
    }
    obstacle->size << 2.0 * half_extents[0], 2.0 * half_extents[1],
        2.0 * half_extents[2];
  } else if (type == "cylinder" || type == "capsule") {
    obstacle->geometry_type = static_cast<int>(
        type == "cylinder" ? FclGeometryType::kCylinder
                           : FclGeometryType::kCapsule);
    obstacle->radius = definition.at("radius").get<double>();
    obstacle->length = definition.at("length").get<double>();
  } else {
    throw std::invalid_argument("unsupported collision type: " + type);
  }
}

// Parses an AddCollisionConstraint JSON definition; throws on invalid input.
ObstaclePrimitive ParseObstaclePrimitive(const std::string &json_data) {
  const nlohmann::json definition = nlohmann::json::parse(json_data);
  const std::string type = definition.at("type").get<std::string>();
  const auto position = definition.at("position").get<std::vector<double>>();
  if (position.size() != 3) {
    throw std::invalid_argument("position must contain 3 values");
  }
  const auto orientation = definition.value(
      "orientation", std::vector<double>{0.0, 0.0, 0.0, 1.0});
  if (orientation.size() != 4) {
    throw std::invalid_argument("orientation must contain 4 values");
  }
  ObstaclePrimitive obstacle;
  for (int index = 0; index < 3; ++index) {
    obstacle.pose[index] = position[static_cast<std::size_t>(index)];
  }
  for (int index = 0; index < 4; ++index) {
    obstacle.pose[index + 3] = orientation[static_cast<std::size_t>(index)];
  }
  ReadObstacleShape(definition, type, &obstacle);
  obstacle.name = definition.value("name", "obstacle");
  if (obstacle.name.empty()) {
    throw std::invalid_argument("collision name must not be empty");
  }
  return obstacle;
}

} // namespace

void IntelPegNode::AddCollision(const AddCollisionConstraint::Request &request,
                                AddCollisionConstraint::Response &response) {
  try {
    const ObstaclePrimitive obstacle = ParseObstaclePrimitive(request.json_data);
    std::lock_guard<std::mutex> lock(collision_mutex_);
    // A name identifies one obstacle; adding it again replaces the previous one.
    const int existing = FindObstacleIndex(obstacle.name);
    if (existing >= 0) {
      collision_checker_.RemoveObstacle(existing);
      obstacle_names_.erase(obstacle_names_.begin() + existing);
    }
    collision_checker_.AddObstaclePrimitive(obstacle.geometry_type,
                                            obstacle.pose, obstacle.size,
                                            obstacle.radius, obstacle.length);
    obstacle_names_.push_back(obstacle.name);
    controller_->ResetCollisionCache();
    response.success = true;
    response.message = "Added collision obstacle '" + obstacle.name + "'";
  } catch (const std::exception &error) {
    response.success = false;
    response.message = error.what();
  }
}

// Caller holds collision_mutex_.
int IntelPegNode::FindObstacleIndex(const std::string &name) const {
  const auto found =
      std::find(obstacle_names_.begin(), obstacle_names_.end(), name);
  return found == obstacle_names_.end()
             ? -1
             : static_cast<int>(std::distance(obstacle_names_.begin(), found));
}

void IntelPegNode::RemoveCollision(
    const RemoveCollisionConstraint::Request &request,
    RemoveCollisionConstraint::Response &response) {
  std::lock_guard<std::mutex> lock(collision_mutex_);
  const int index = FindObstacleIndex(request.name);
  if (index < 0) {
    response.success = false;
    response.message = "Collision obstacle not found: " + request.name;
    return;
  }
  collision_checker_.RemoveObstacle(index);
  obstacle_names_.erase(obstacle_names_.begin() + index);
  controller_->ResetCollisionCache();
  response.success = true;
  response.message = "Removed collision obstacle '" + request.name + "'";
}

void IntelPegNode::UpdateCollisionPoseByName(
    const UpdateCollisionPose::Request &request,
    UpdateCollisionPose::Response &response) {
  std::lock_guard<std::mutex> lock(collision_mutex_);
  const int index = FindObstacleIndex(request.name);
  if (index < 0) {
    response.success = false;
    response.message = "Collision obstacle not found: " + request.name;
    return;
  }
  Eigen::VectorXd pose(7);
  pose << request.position[0], request.position[1], request.position[2],
      request.orientation[0], request.orientation[1], request.orientation[2],
      request.orientation[3];
  // An all-zero orientation keeps the current one.
  if (pose.tail<4>().isZero(0.0)) {
    pose.tail<4>() =
        MatrixToPoseXyzw(collision_checker_.ObstacleTransform(index)).tail<4>();
  }
  collision_checker_.SetObstaclePose(index, pose);
  controller_->ResetCollisionCache();
  response.success = true;
  response.message = "Updated collision obstacle '" + request.name + "'";
}

} // namespace policy_execution_guardrails
