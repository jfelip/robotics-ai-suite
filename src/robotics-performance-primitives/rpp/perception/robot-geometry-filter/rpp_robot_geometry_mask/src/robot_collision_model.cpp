// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "rpp_robot_geometry_mask/robot_collision_model.hpp"

#include <geometric_shapes/body_operations.h>
#include <geometric_shapes/mesh_operations.h>
#include <geometric_shapes/shapes.h>
#include <urdf/model.h>
#include <urdf_model/joint.h>
#include <urdf_model/link.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>

namespace rpp_robot_geometry_mask
{
namespace
{

Eigen::Isometry3d pose_to_eigen(const urdf::Pose & pose)
{
  Eigen::Quaterniond rotation(pose.rotation.w, pose.rotation.x, pose.rotation.y, pose.rotation.z);
  if (rotation.norm() == 0.0) {
    rotation = Eigen::Quaterniond::Identity();
  } else {
    rotation.normalize();
  }
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = rotation.toRotationMatrix();
  transform.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  return transform;
}

std::unique_ptr<shapes::Shape> make_shape(const urdf::Geometry & geometry)
{
  switch (geometry.type) {
    case urdf::Geometry::SPHERE: {
      const auto & sphere = static_cast<const urdf::Sphere &>(geometry);
      return std::make_unique<shapes::Sphere>(sphere.radius);
    }
    case urdf::Geometry::BOX: {
      const auto & box = static_cast<const urdf::Box &>(geometry);
      return std::make_unique<shapes::Box>(box.dim.x, box.dim.y, box.dim.z);
    }
    case urdf::Geometry::CYLINDER: {
      const auto & cylinder = static_cast<const urdf::Cylinder &>(geometry);
      return std::make_unique<shapes::Cylinder>(cylinder.radius, cylinder.length);
    }
    case urdf::Geometry::MESH: {
      const auto & mesh = static_cast<const urdf::Mesh &>(geometry);
      Eigen::Vector3d scale(mesh.scale.x, mesh.scale.y, mesh.scale.z);
      auto * loaded_mesh = shapes::createMeshFromResource(mesh.filename, scale);
      if (loaded_mesh == nullptr) {
        throw std::runtime_error("failed to load collision mesh: " + mesh.filename);
      }
      return std::unique_ptr<shapes::Shape>(loaded_mesh);
    }
    default:
      throw std::invalid_argument("unsupported URDF collision geometry type");
  }
}

Eigen::Isometry3d joint_motion(const urdf::Joint & joint, const double position)
{
  Eigen::Isometry3d motion = Eigen::Isometry3d::Identity();
  Eigen::Vector3d axis(joint.axis.x, joint.axis.y, joint.axis.z);
  const double norm = axis.norm();
  if (norm > 0.0) {
    axis /= norm;
  }
  if (joint.type == urdf::Joint::REVOLUTE || joint.type == urdf::Joint::CONTINUOUS) {
    motion.linear() = Eigen::AngleAxisd(position, axis).toRotationMatrix();
  } else if (joint.type == urdf::Joint::PRISMATIC) {
    motion.translation() = position * axis;
  }
  return motion;
}

}  // namespace

RobotCollisionModel::RobotCollisionModel(
  const std::string & urdf_xml, const std::string & root_link, const double padding)
: model_(std::make_unique<urdf::Model>()), root_link_(root_link)
{
  if (!std::isfinite(padding) || padding < 0.0) {
    throw std::invalid_argument("collision padding must be finite and nonnegative");
  }
  if (!model_->initString(urdf_xml)) {
    throw std::invalid_argument("failed to parse robot_description URDF");
  }
  if (!model_->getLink(root_link_)) {
    throw std::invalid_argument("robot root link not found in URDF: " + root_link_);
  }
  model_root_ = model_->getRoot();
  if (!model_root_) {
    throw std::invalid_argument("robot_description URDF has no root link");
  }
  collect_subtree(model_root_, padding);
  std::sort(required_joint_names_.begin(), required_joint_names_.end());
  required_joint_names_.erase(
    std::unique(required_joint_names_.begin(), required_joint_names_.end()),
    required_joint_names_.end());
  if (collision_bodies_.empty()) {
    throw std::invalid_argument("robot model contains no collision geometry");
  }
}

RobotCollisionModel::~RobotCollisionModel() = default;

const std::vector<std::string> & RobotCollisionModel::required_joint_names() const
{
  return required_joint_names_;
}

const std::vector<CollisionBody> & RobotCollisionModel::collision_bodies() const
{
  return collision_bodies_;
}

void RobotCollisionModel::collect_subtree(
  const urdf::LinkConstSharedPtr & link, const double padding)
{
  std::vector<urdf::CollisionSharedPtr> collisions = link->collision_array;
  if (collisions.empty() && link->collision) {
    collisions.push_back(link->collision);
  }
  for (const auto & collision : collisions) {
    if (!collision || !collision->geometry) {
      throw std::invalid_argument("link has an empty collision element: " + link->name);
    }
    auto shape = make_shape(*collision->geometry);
    bodies::BodyPtr body(bodies::createBodyFromShape(shape.get()));
    if (!body) {
      throw std::runtime_error("failed to create collision body for link: " + link->name);
    }
    body->setPadding(padding);
    collision_bodies_.push_back(
      CollisionBody{link->name, pose_to_eigen(collision->origin), std::move(body)});
  }

  for (const auto & child : link->child_links) {
    if (!child || !child->parent_joint) {
      throw std::invalid_argument("URDF subtree contains a child without a parent joint");
    }
    const auto & joint = child->parent_joint;
    if (
      joint->type == urdf::Joint::FLOATING || joint->type == urdf::Joint::PLANAR ||
      joint->type == urdf::Joint::UNKNOWN) {
      throw std::invalid_argument("unsupported joint type: " + joint->name);
    }
    subtree_joints_[joint->name] = joint;
    if (joint->type != urdf::Joint::FIXED && !joint->mimic) {
      required_joint_names_.push_back(joint->name);
    }
    collect_subtree(child, padding);
  }
}

double RobotCollisionModel::resolve_joint_position(
  const urdf::JointConstSharedPtr & joint,
  const std::unordered_map<std::string, double> & joint_positions,
  std::set<std::string> * resolving) const
{
  if (joint->type == urdf::Joint::FIXED) {
    return 0.0;
  }
  if (!resolving->insert(joint->name).second) {
    throw std::invalid_argument("cyclic mimic joint dependency at: " + joint->name);
  }

  double position = 0.0;
  if (joint->mimic) {
    const auto driver = subtree_joints_.find(joint->mimic->joint_name);
    if (driver == subtree_joints_.end()) {
      throw std::invalid_argument(
        "mimic driver is outside robot subtree: " + joint->mimic->joint_name);
    }
    position = joint->mimic->multiplier *
                 resolve_joint_position(driver->second, joint_positions, resolving) +
               joint->mimic->offset;
  } else {
    const auto found = joint_positions.find(joint->name);
    if (found == joint_positions.end()) {
      throw std::invalid_argument("joint state is missing: " + joint->name);
    }
    position = found->second;
  }
  resolving->erase(joint->name);
  if (!std::isfinite(position)) {
    throw std::invalid_argument("joint position is not finite: " + joint->name);
  }
  return position;
}

void RobotCollisionModel::compute_link_transforms(
  const urdf::LinkConstSharedPtr & link, const Eigen::Isometry3d & root_to_link,
  const std::unordered_map<std::string, double> & joint_positions,
  std::unordered_map<std::string, Eigen::Isometry3d> * transforms) const
{
  (*transforms)[link->name] = root_to_link;
  for (const auto & child : link->child_links) {
    const auto & joint = child->parent_joint;
    std::set<std::string> resolving;
    const double position = resolve_joint_position(joint, joint_positions, &resolving);
    const Eigen::Isometry3d root_to_child = root_to_link *
                                            pose_to_eigen(joint->parent_to_joint_origin_transform) *
                                            joint_motion(*joint, position);
    compute_link_transforms(child, root_to_child, joint_positions, transforms);
  }
}

void RobotCollisionModel::update(const std::unordered_map<std::string, double> & joint_positions)
{
  std::unordered_map<std::string, Eigen::Isometry3d> transforms;
  compute_link_transforms(model_root_, Eigen::Isometry3d::Identity(), joint_positions, &transforms);
  const auto root_transform = transforms.find(root_link_);
  if (root_transform == transforms.end()) {
    throw std::runtime_error("missing computed transform for root link: " + root_link_);
  }
  const Eigen::Isometry3d model_to_root = root_transform->second.inverse();
  for (auto & collision : collision_bodies_) {
    const auto transform = transforms.find(collision.link_name);
    if (transform == transforms.end()) {
      throw std::runtime_error("missing computed transform for link: " + collision.link_name);
    }
    collision.body->setPose(model_to_root * transform->second * collision.link_to_collision);
  }
}

}  // namespace rpp_robot_geometry_mask