// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <Eigen/Core>

#include <functional>
#include <string>
#include <unordered_map>
#include <vector>

namespace policy_execution_guardrails::intel_peg {

// JointType uses the native fixed/revolute/prismatic encoding. Movable axes
// are normalized; mimic drivers can be outside the geometry's attachment path.
struct AttachmentJointDescription {
  std::string name;
  int joint_type{0};
  Eigen::Matrix4d origin{Eigen::Matrix4d::Identity()};
  Eigen::Vector3d axis{Eigen::Vector3d::UnitZ()};
  std::string mimic_driver;
  double mimic_multiplier{1.0};
  double mimic_offset{0.0};
};

struct CollisionGeometryDescription {
  int link_index{-1};
  bool static_obstacle{false};
  // Single-moving paths retain the legacy prefix/origin and suffix layout.
  // Multiple-moving paths have an empty attachment_joint_name and identity
  // attachment_joint_origin: local_transform is the complete branch pose at
  // independent q=0 (including recursive mimic offsets), for diagnostics only.
  // An evaluator must compose path origins/motions and collision_origin instead.
  bool moving_attachment{false};
  std::string attachment_joint_name;
  Eigen::Matrix4d attachment_joint_origin{Eigen::Matrix4d::Identity()};
  Eigen::Vector3d attachment_axis{Eigen::Vector3d::UnitZ()};
  int attachment_joint_type{0};
  Eigen::Matrix4d world_transform{Eigen::Matrix4d::Identity()};
  int geometry_type{0};
  Eigen::Matrix4d local_transform{Eigen::Matrix4d::Identity()};
  Eigen::Vector3d size{Eigen::Vector3d::Zero()};
  double radius{0.0};
  double length{0.0};
  Eigen::MatrixXd vertices;
  Eigen::MatrixXi faces;
  std::string source_link_name;
  // Ordered nearest-chain-anchor -> source joints, including fixed joints.
  // Strict chain links have an empty path. For external static links, the
  // anchor is the common ancestor with the base; world_transform already
  // includes the inverse common-ancestor -> base transform, in solver-base
  // coordinates. Static local_transform is just collision_origin.
  std::vector<std::string> attachment_path;
  Eigen::Matrix4d collision_origin{Eigen::Matrix4d::Identity()};
};

struct ChainDescription {
  Eigen::MatrixXd origin_transforms;
  Eigen::MatrixXd joint_axes;
  Eigen::VectorXi joint_types;
  Eigen::VectorXi actuated_indices;
  Eigen::VectorXi q_index_by_joint;
  Eigen::VectorXi mimic_driver_indices;
  Eigen::VectorXd mimic_multipliers;
  Eigen::VectorXd mimic_offsets;
  Eigen::VectorXd q_min;
  Eigen::VectorXd q_max;
  Eigen::VectorXd v_max;
  Eigen::VectorXd q_mid;
  std::vector<std::string> joint_names;
  std::vector<std::string> link_names;
  std::vector<std::string> all_link_names;
  std::unordered_map<std::string, std::string> parent_link_by_name;
  std::vector<CollisionGeometryDescription> collision_geometries;
  // Only collision-path joints and their recursive mimic dependencies are
  // required here. These records do not add controlled/passive solver DOFs.
  std::unordered_map<std::string, AttachmentJointDescription>
      attachment_joint_models;
  // One entry for every link with a parent, including non-collision branches.
  // The model root has no entry; only actual URDF fixed joints are true.
  std::unordered_map<std::string, bool> fixed_to_parent_by_name;
};

// Receives the original URDF mesh filename and returns an Assimp-readable path.
using MeshFilenameResolver =
    std::function<std::string(const std::string &)>;

// An empty resolver preserves package:// lookup through ament_index_cpp and
// absolute paths (also accepting file:// paths). The file entry point resolves
// relative mesh paths against the actual URDF file's parent, without changing
// cwd. XML has no source directory: relative meshes use cwd unless a resolver
// is supplied. A supplied resolver overrides all default resource resolution
// and receives the original filename. Neither entry point needs a ROS node or
// rclcpp initialization. Both share the production model-processing path.
ChainDescription BuildChainDescription(
    const std::string &urdf_path, const std::string &base_link,
    const std::string &ee_link,
    const MeshFilenameResolver &mesh_filename_resolver = {});

ChainDescription BuildChainDescriptionFromXml(
    const std::string &urdf_xml, const std::string &base_link,
    const std::string &ee_link,
    const MeshFilenameResolver &mesh_filename_resolver = {});

} // namespace policy_execution_guardrails::intel_peg