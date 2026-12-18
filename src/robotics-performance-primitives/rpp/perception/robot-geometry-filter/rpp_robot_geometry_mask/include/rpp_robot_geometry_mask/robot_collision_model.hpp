// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <geometric_shapes/bodies.h>
#include <urdf_model/types.h>

#include <Eigen/Geometry>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace urdf
{
class Joint;
class Link;
class Model;
}  // namespace urdf

namespace rpp_robot_geometry_mask
{

struct CollisionBody
{
  std::string link_name;
  Eigen::Isometry3d link_to_collision{Eigen::Isometry3d::Identity()};
  bodies::BodyPtr body;
};

class RobotCollisionModel
{
public:
  RobotCollisionModel(const std::string & urdf_xml, const std::string & root_link, double padding);
  ~RobotCollisionModel();

  RobotCollisionModel(const RobotCollisionModel &) = delete;
  RobotCollisionModel & operator=(const RobotCollisionModel &) = delete;

  /// Joints that must be present in every joint state (mimic joints are driven by their source).
  const std::vector<std::string> & required_joint_names() const;
  const std::vector<CollisionBody> & collision_bodies() const;

  /// Places every collision body for the joint positions, in the root link frame.
  void update(const std::unordered_map<std::string, double> & joint_positions);

private:
  void collect_subtree(const urdf::LinkConstSharedPtr & link, double padding);
  void compute_link_transforms(
    const urdf::LinkConstSharedPtr & link, const Eigen::Isometry3d & root_to_link,
    const std::unordered_map<std::string, double> & joint_positions,
    std::unordered_map<std::string, Eigen::Isometry3d> * transforms) const;
  double resolve_joint_position(
    const urdf::JointConstSharedPtr & joint,
    const std::unordered_map<std::string, double> & joint_positions,
    std::set<std::string> * resolving) const;

  std::unique_ptr<urdf::Model> model_;
  std::string root_link_;
  urdf::LinkConstSharedPtr model_root_;
  std::vector<std::string> required_joint_names_;
  std::map<std::string, urdf::JointConstSharedPtr> subtree_joints_;
  std::vector<CollisionBody> collision_bodies_;
};

}  // namespace rpp_robot_geometry_mask