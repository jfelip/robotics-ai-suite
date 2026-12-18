// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "policy_execution_guardrails/intel_peg/urdf_collision_model.hpp"

#include "policy_execution_guardrails/intel_peg/fcl_collision_rows.hpp"
#include "policy_execution_guardrails/intel_peg/kinematic_chain.hpp"

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <urdf/model.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace policy_execution_guardrails::intel_peg {
namespace {

constexpr double kDefaultJointLimit = 6.283185307179586;
constexpr double kDefaultVelocityLimit = 2.0;

Eigen::Matrix4d UrdfPoseToMatrix(const urdf::Pose &pose);

std::string ResolveMeshFilename(
    const std::string &filename,
    const std::filesystem::path &urdf_directory = {}) {
  constexpr char kPackagePrefix[] = "package://";
  if (filename.rfind(kPackagePrefix, 0) != 0) {
    constexpr char kFilePrefix[] = "file://";
    const std::string path = filename.rfind(kFilePrefix, 0) == 0
        ? filename.substr(sizeof(kFilePrefix) - 1)
        : filename;
    if (path.empty() || path.find("://") != std::string::npos ||
        std::filesystem::path(path).is_absolute() || urdf_directory.empty()) {
      return path;
    }
    return (urdf_directory / path).lexically_normal().string();
  }
  const std::string package_path = filename.substr(sizeof(kPackagePrefix) - 1);
  const auto separator = package_path.find('/');
  if (separator == std::string::npos) {
    throw std::invalid_argument("invalid package mesh URI: " + filename);
  }
  const std::string package_name = package_path.substr(0, separator);
  return ament_index_cpp::get_package_share_directory(package_name) +
         package_path.substr(separator);
}

CollisionGeometryDescription LoadMeshCollision(
    const urdf::Collision &collision, const int link_index,
    const MeshFilenameResolver &mesh_filename_resolver) {
  const auto mesh = dynamic_cast<const urdf::Mesh *>(collision.geometry.get());
  if (mesh == nullptr) {
    throw std::invalid_argument("collision geometry is not a mesh");
  }
  const std::string filename = mesh_filename_resolver
      ? mesh_filename_resolver(mesh->filename)
      : ResolveMeshFilename(mesh->filename);
  Assimp::Importer importer;
  const aiScene *scene = importer.ReadFile(
      filename, aiProcess_Triangulate | aiProcess_JoinIdenticalVertices |
          aiProcess_PreTransformVertices);
  if (scene == nullptr || !scene->HasMeshes()) {
    throw std::invalid_argument("failed to load collision mesh: " + filename +
                                " (" + importer.GetErrorString() + ")");
  }

  std::size_t vertex_count = 0;
  std::size_t face_count = 0;
  for (unsigned int mesh_index = 0; mesh_index < scene->mNumMeshes;
       ++mesh_index) {
    vertex_count += scene->mMeshes[mesh_index]->mNumVertices;
    face_count += scene->mMeshes[mesh_index]->mNumFaces;
  }
  CollisionGeometryDescription result;
  result.link_index = link_index;
  result.geometry_type =
      static_cast<int>(intel_peg::FclGeometryType::kMesh);
  result.local_transform = UrdfPoseToMatrix(collision.origin);
  result.vertices.resize(static_cast<int>(vertex_count), 3);
  result.faces.resize(static_cast<int>(face_count), 3);
  const Eigen::Vector3d scale(mesh->scale.x, mesh->scale.y, mesh->scale.z);
  std::size_t vertex_offset = 0;
  std::size_t face_offset = 0;
  for (unsigned int mesh_index = 0; mesh_index < scene->mNumMeshes;
       ++mesh_index) {
    const aiMesh *input = scene->mMeshes[mesh_index];
    for (unsigned int vertex = 0; vertex < input->mNumVertices; ++vertex) {
      result.vertices.row(static_cast<int>(vertex_offset + vertex)) <<
          scale.x() * input->mVertices[vertex].x,
          scale.y() * input->mVertices[vertex].y,
          scale.z() * input->mVertices[vertex].z;
    }
    for (unsigned int face = 0; face < input->mNumFaces; ++face) {
      const aiFace &input_face = input->mFaces[face];
      if (input_face.mNumIndices != 3) {
        throw std::invalid_argument("collision mesh is not triangulated: " +
                                    filename);
      }
      result.faces.row(static_cast<int>(face_offset + face)) <<
          static_cast<int>(vertex_offset + input_face.mIndices[0]),
          static_cast<int>(vertex_offset + input_face.mIndices[1]),
          static_cast<int>(vertex_offset + input_face.mIndices[2]);
    }
    vertex_offset += input->mNumVertices;
    face_offset += input->mNumFaces;
  }
  return result;
}

Eigen::Matrix4d UrdfPoseToMatrix(const urdf::Pose &pose) {
  Eigen::Quaterniond rotation(pose.rotation.w, pose.rotation.x, pose.rotation.y,
                              pose.rotation.z);
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = rotation.normalized().toRotationMatrix();
  transform(0, 3) = pose.position.x;
  transform(1, 3) = pose.position.y;
  transform(2, 3) = pose.position.z;
  return transform;
}

std::vector<urdf::JointSharedPtr> FindSerialChain(const urdf::Model &model,
                                                  const std::string &base_link,
                                                  const std::string &ee_link) {
  auto current_link = model.getLink(ee_link);
  if (!current_link) {
    throw std::invalid_argument("end-effector link not found in URDF: " +
                                ee_link);
  }

  std::vector<urdf::JointSharedPtr> reverse_joints;
  while (current_link->name != base_link) {
    const auto joint = current_link->parent_joint;
    if (!joint) {
      throw std::invalid_argument("base link '" + base_link +
                                  "' is not an ancestor of '" + ee_link + "'");
    }
    reverse_joints.push_back(joint);
    current_link = model.getLink(joint->parent_link_name);
    if (!current_link) {
      throw std::invalid_argument("joint references missing parent link: " +
                                  joint->name);
    }
  }
  std::reverse(reverse_joints.begin(), reverse_joints.end());
  if (reverse_joints.empty()) {
    throw std::invalid_argument("base and end-effector links are identical");
  }
  return reverse_joints;
}

int NativeJointType(const urdf::Joint &joint) {
  if (joint.type == urdf::Joint::FIXED) {
    return static_cast<int>(intel_peg::JointType::kFixed);
  }
  if (joint.type == urdf::Joint::REVOLUTE ||
      joint.type == urdf::Joint::CONTINUOUS) {
    return static_cast<int>(intel_peg::JointType::kRevolute);
  }
  if (joint.type == urdf::Joint::PRISMATIC) {
    return static_cast<int>(intel_peg::JointType::kPrismatic);
  }
  throw std::invalid_argument("unsupported URDF joint type: " +
                              joint.name);
}

// Traverse only collision-relevant joints. An unsupported visual-only joint
// must not prevent loading, but a mimic driver is needed even off the path.
class AttachmentModelBuilder {
public:
  AttachmentModelBuilder(
      const urdf::Model &model,
      std::unordered_map<std::string, AttachmentJointDescription> &models)
      : model_(model), models_(models) {}

  double AddJoint(const std::string &name) {
    const auto cached = default_positions_.find(name);
    if (cached != default_positions_.end()) {
      return cached->second;
    }
    const auto joint = model_.getJoint(name);
    if (!joint) {
      throw std::invalid_argument("missing attachment joint: " + name);
    }
    if (!visiting_.insert(name).second) {
      throw std::invalid_argument("attachment mimic cycle involving joint: " +
                                  name);
    }

    AttachmentJointDescription result;
    result.name = name;
    result.joint_type = NativeJointType(*joint);
    result.origin = UrdfPoseToMatrix(joint->parent_to_joint_origin_transform);
    double default_position = 0.0;
    if (joint->type != urdf::Joint::FIXED) {
      result.axis << joint->axis.x, joint->axis.y, joint->axis.z;
      if (!result.axis.allFinite()) {
        throw std::invalid_argument("zero or nonfinite attachment joint axis: " +
                                    name);
      }
      // Scale first so normalization also handles very large/small finite axes.
      const double axis_scale = result.axis.cwiseAbs().maxCoeff();
      if (axis_scale == 0.0) {
        throw std::invalid_argument("zero or nonfinite attachment joint axis: " +
                                    name);
      }
      result.axis /= axis_scale;
      result.axis.normalize();
      if (joint->mimic) {
        result.mimic_driver = joint->mimic->joint_name;
        result.mimic_multiplier = joint->mimic->multiplier;
        result.mimic_offset = joint->mimic->offset;
        if (!std::isfinite(result.mimic_multiplier) ||
            !std::isfinite(result.mimic_offset)) {
          throw std::invalid_argument(
              "invalid mimic multiplier/offset for attachment joint: " + name);
        }
        if (result.mimic_driver.empty() ||
            !model_.getJoint(result.mimic_driver)) {
          throw std::invalid_argument("missing mimic driver '" +
                                      result.mimic_driver + "' for joint: " +
                                      name);
        }
        default_position = result.mimic_multiplier *
                               AddJoint(result.mimic_driver) +
                           result.mimic_offset;
        if (!std::isfinite(default_position)) {
          throw std::invalid_argument("nonfinite default mimic position: " +
                                      name);
        }
      }
    }
    models_.emplace(name, std::move(result));
    visiting_.erase(name);
    default_positions_.emplace(name, default_position);
    return default_position;
  }

private:
  const urdf::Model &model_;
  std::unordered_map<std::string, AttachmentJointDescription> &models_;
  std::unordered_map<std::string, double> default_positions_;
  std::unordered_set<std::string> visiting_;
};

Eigen::Matrix4d AttachmentMotion(const AttachmentJointDescription &joint,
                                 const double position) {
  Eigen::Matrix4d motion = Eigen::Matrix4d::Identity();
  if (joint.joint_type == static_cast<int>(JointType::kRevolute)) {
    motion.block<3, 3>(0, 0) =
        Eigen::AngleAxisd(position, joint.axis).toRotationMatrix();
  } else if (joint.joint_type == static_cast<int>(JointType::kPrismatic)) {
    motion.block<3, 1>(0, 3) = position * joint.axis;
  }
  return motion;
}

// The same shape parser serves chain, robot branch, attachment and static
// geometry. Resource failures add identity here, never affect classification.
CollisionGeometryDescription ParseCollision(
    const urdf::Collision &collision, const std::string &source_link_name,
    const std::size_t collision_index,
    const MeshFilenameResolver &mesh_filename_resolver) {
  const std::string identity = "source link '" + source_link_name +
                               "', collision index " +
                               std::to_string(collision_index);
  if (!collision.geometry) {
    throw std::invalid_argument("missing collision geometry on " + identity);
  }
  CollisionGeometryDescription geometry;
  switch (collision.geometry->type) {
  case urdf::Geometry::BOX: {
    const auto box = dynamic_cast<const urdf::Box *>(collision.geometry.get());
    geometry.geometry_type = static_cast<int>(FclGeometryType::kBox);
    geometry.size << box->dim.x, box->dim.y, box->dim.z;
    break;
  }
  case urdf::Geometry::SPHERE: {
    const auto sphere =
        dynamic_cast<const urdf::Sphere *>(collision.geometry.get());
    geometry.geometry_type = static_cast<int>(FclGeometryType::kSphere);
    geometry.radius = sphere->radius;
    break;
  }
  case urdf::Geometry::CYLINDER: {
    const auto cylinder =
        dynamic_cast<const urdf::Cylinder *>(collision.geometry.get());
    geometry.geometry_type = static_cast<int>(FclGeometryType::kCylinder);
    geometry.radius = cylinder->radius;
    geometry.length = cylinder->length;
    break;
  }
  case urdf::Geometry::MESH:
    try {
      geometry = LoadMeshCollision(collision, -1, mesh_filename_resolver);
    } catch (const std::exception &error) {
      std::throw_with_nested(std::invalid_argument(
          "collision mesh/resource failure on " + identity + ": " +
          error.what()));
    }
    break;
  default:
    throw std::invalid_argument("unsupported URDF collision geometry on " +
                                identity);
  }
  geometry.source_link_name = source_link_name;
  geometry.collision_origin = UrdfPoseToMatrix(collision.origin);
  geometry.local_transform = geometry.collision_origin;
  return geometry;
}

// Builds one ChainDescription from a parsed model. Construct per call; Build()
// moves the result out and must be called exactly once.
class ChainDescriptionBuilder {
public:
  ChainDescriptionBuilder(const urdf::Model &model, const std::string &base_link,
                          const std::string &ee_link,
                          const MeshFilenameResolver &mesh_filename_resolver)
      : model_(model), base_link_(base_link),
        joints_(FindSerialChain(model, base_link, ee_link)),
        mesh_filename_resolver_(mesh_filename_resolver),
        attachment_models_(model, description_.attachment_joint_models) {}

  ChainDescription Build() {
    IndexSerialChain();
    InitializeDescription();
    for (int index = 0; index < static_cast<int>(joints_.size()); ++index) {
      DescribeChainJoint(index);
    }
    description_.q_mid = 0.5 * (description_.q_min + description_.q_max);
    AddChainLinkCollisions();
    IndexBaseAncestry();
    // model.links_ is name-ordered. Emit each off-chain source exactly once,
    // after the strict chain inventory, preserving collision element order.
    for (const auto &[link_name, link] : model_.links_) {
      if (chain_link_indices_.count(link_name) != 0u || !link ||
          link->collision_array.empty()) {
        continue;
      }
      AddOffChainCollisions(link_name, link);
    }
    return std::move(description_);
  }

private:
  void IndexSerialChain() {
    for (int index = 0; index < static_cast<int>(joints_.size()); ++index) {
      const auto &joint = joints_[index];
      chain_index_by_name_[joint->name] = index;
      const bool movable = joint->type != urdf::Joint::FIXED;
      if (movable && !joint->mimic) {
        q_index_by_name_[joint->name] =
            static_cast<int>(actuated_indices_.size());
        actuated_indices_.push_back(index);
        description_.joint_names.push_back(joint->name);
      }
    }
    if (actuated_indices_.empty()) {
      throw std::invalid_argument("URDF chain has no actuated joints");
    }
  }

  void InitializeDescription() {
    const int num_joints = static_cast<int>(joints_.size());
    description_.origin_transforms = Eigen::MatrixXd::Zero(num_joints, 16);
    description_.joint_axes = Eigen::MatrixXd::Zero(num_joints, 3);
    description_.joint_types = Eigen::VectorXi::Zero(num_joints);
    description_.actuated_indices = Eigen::Map<Eigen::VectorXi>(
        actuated_indices_.data(), static_cast<int>(actuated_indices_.size()));
    description_.q_index_by_joint = Eigen::VectorXi::Constant(num_joints, -1);
    description_.mimic_driver_indices =
        Eigen::VectorXi::Constant(num_joints, -1);
    description_.mimic_multipliers = Eigen::VectorXd::Ones(num_joints);
    description_.mimic_offsets = Eigen::VectorXd::Zero(num_joints);
    const int num_dof = static_cast<int>(actuated_indices_.size());
    description_.q_min =
        Eigen::VectorXd::Constant(num_dof, -kDefaultJointLimit);
    description_.q_max = Eigen::VectorXd::Constant(num_dof, kDefaultJointLimit);
    description_.v_max =
        Eigen::VectorXd::Constant(num_dof, kDefaultVelocityLimit);
    description_.link_names.reserve(static_cast<std::size_t>(num_joints + 1));
    description_.link_names.push_back(base_link_);
    for (const auto &joint : joints_) {
      description_.link_names.push_back(joint->child_link_name);
    }
    description_.all_link_names.reserve(model_.links_.size());
    for (const auto &[link_name, link] : model_.links_) {
      description_.all_link_names.push_back(link_name);
      if (link && link->parent_joint) {
        description_.parent_link_by_name[link_name] =
            link->parent_joint->parent_link_name;
        description_.fixed_to_parent_by_name[link_name] =
            link->parent_joint->type == urdf::Joint::FIXED;
      }
    }
  }

  void DescribeChainJoint(const int index) {
    const auto &joint = joints_[index];
    const Eigen::Matrix4d origin =
        UrdfPoseToMatrix(joint->parent_to_joint_origin_transform);
    for (int row = 0; row < 4; ++row) {
      for (int col = 0; col < 4; ++col) {
        description_.origin_transforms(index, 4 * row + col) = origin(row, col);
      }
    }
    description_.joint_axes.row(index) << joint->axis.x, joint->axis.y,
        joint->axis.z;
    const double axis_norm = description_.joint_axes.row(index).norm();
    if (axis_norm > 1e-12) {
      description_.joint_axes.row(index) /= axis_norm;
    }
    description_.joint_types[index] = NativeJointType(*joint);
    if (joint->mimic) {
      DescribeMimicJoint(index);
    } else {
      DescribeActuatedJointLimits(index);
    }
  }

  void DescribeMimicJoint(const int index) {
    const auto &joint = joints_[index];
    const auto driver = chain_index_by_name_.find(joint->mimic->joint_name);
    if (driver == chain_index_by_name_.end()) {
      throw std::invalid_argument("mimic driver is outside serial chain: " +
                                  joint->mimic->joint_name);
    }
    const auto &driver_joint = joints_[driver->second];
    if (driver_joint->mimic ||
        q_index_by_name_.count(driver_joint->name) == 0) {
      throw std::invalid_argument(
          "mimic driver must be a directly actuated joint: " +
          joint->mimic->joint_name);
    }
    description_.mimic_driver_indices[index] = driver->second;
    description_.mimic_multipliers[index] = joint->mimic->multiplier;
    description_.mimic_offsets[index] = joint->mimic->offset;
  }

  void DescribeActuatedJointLimits(const int index) {
    const auto &joint = joints_[index];
    const auto q_index = q_index_by_name_.find(joint->name);
    if (q_index == q_index_by_name_.end()) {
      return;
    }
    const int dof_index = q_index->second;
    description_.q_index_by_joint[index] = dof_index;
    if (!joint->limits) {
      return;
    }
    if (joint->type != urdf::Joint::CONTINUOUS) {
      description_.q_min[dof_index] = joint->limits->lower;
      description_.q_max[dof_index] = joint->limits->upper;
    }
    if (joint->limits->velocity > 0.0) {
      description_.v_max[dof_index] = joint->limits->velocity;
    }
  }

  void AddLinkCollisions(const urdf::LinkConstSharedPtr &link,
                         const CollisionGeometryDescription &placement) {
    for (std::size_t index = 0; index < link->collision_array.size(); ++index) {
      const auto &collision = link->collision_array[index];
      if (!collision) {
        throw std::invalid_argument("null collision on source link '" +
                                    link->name + "', collision index " +
                                    std::to_string(index));
      }
      auto geometry =
          ParseCollision(*collision, link->name, index, mesh_filename_resolver_);
      geometry.link_index = placement.link_index;
      geometry.static_obstacle = placement.static_obstacle;
      geometry.moving_attachment = placement.moving_attachment;
      geometry.attachment_joint_name = placement.attachment_joint_name;
      geometry.attachment_joint_origin = placement.attachment_joint_origin;
      geometry.attachment_axis = placement.attachment_axis;
      geometry.attachment_joint_type = placement.attachment_joint_type;
      geometry.world_transform = placement.world_transform;
      geometry.attachment_path = placement.attachment_path;
      geometry.local_transform =
          placement.local_transform * geometry.collision_origin;
      description_.collision_geometries.push_back(std::move(geometry));
    }
  }

  void AddChainLinkCollisions() {
    const std::size_t num_links = joints_.size() + 1;
    chain_link_moves_.assign(num_links, false);
    base_to_rigid_chain_link_.assign(num_links, Eigen::Matrix4d::Identity());
    for (int link_index = 0;
         link_index < static_cast<int>(description_.link_names.size());
         ++link_index) {
      chain_link_indices_[description_.link_names[link_index]] = link_index;
      if (link_index > 0) {
        const auto &joint = joints_[link_index - 1];
        chain_link_moves_[link_index] = chain_link_moves_[link_index - 1] ||
                                        joint->type != urdf::Joint::FIXED;
        if (!chain_link_moves_[link_index]) {
          base_to_rigid_chain_link_[link_index] =
              base_to_rigid_chain_link_[link_index - 1] *
              UrdfPoseToMatrix(joint->parent_to_joint_origin_transform);
        }
      }
      // Strict chain links remain robot geometry, including the stationary
      // base.
      CollisionGeometryDescription placement;
      placement.link_index = link_index;
      AddLinkCollisions(model_.getLink(description_.link_names[link_index]),
                        placement);
    }
  }

  // Record ancestry without requiring a fixed base-to-root relationship. Only
  // the two legs to an external collider's nearest common ancestor must be
  // fixed; motion above that common ancestor cancels in solver-base
  // coordinates.
  void IndexBaseAncestry() {
    auto base_ancestor = model_.getLink(base_link_);
    while (base_ancestor) {
      base_ancestor_depth_[base_ancestor->name] = reverse_base_joints_.size();
      const auto joint = base_ancestor->parent_joint;
      if (!joint) {
        break;
      }
      reverse_base_joints_.push_back(joint);
      base_ancestor = model_.getLink(joint->parent_link_name);
      if (!base_ancestor) {
        throw std::invalid_argument("joint references missing parent link: " +
                                    joint->name);
      }
    }
  }

  void AddOffChainCollisions(const std::string &link_name,
                             const urdf::LinkConstSharedPtr &link) {
    std::vector<urdf::JointSharedPtr> branch_joints;
    const auto branch_root = FindBranchRoot(link_name, link, &branch_joints);
    CollisionGeometryDescription placement;
    for (const auto &joint : branch_joints) {
      placement.attachment_path.push_back(joint->name);
    }
    const auto anchor = chain_link_indices_.find(branch_root->name);
    if (anchor == chain_link_indices_.end()) {
      PlaceExternalStatic(link_name, branch_root->name, branch_joints,
                          &placement);
    } else {
      PlaceAttachment(anchor->second, branch_joints, &placement);
    }
    AddLinkCollisions(link, placement);
  }

  // Nearest chain link or base ancestor above link; branch_joints receives
  // the joints from that root down to link.
  urdf::LinkConstSharedPtr
  FindBranchRoot(const std::string &link_name,
                 const urdf::LinkConstSharedPtr &link,
                 std::vector<urdf::JointSharedPtr> *branch_joints) const {
    urdf::LinkConstSharedPtr current_link = link;
    while (chain_link_indices_.count(current_link->name) == 0u &&
           base_ancestor_depth_.count(current_link->name) == 0u) {
      const auto parent_joint = current_link->parent_joint;
      if (!parent_joint) {
        throw std::invalid_argument("unsupported collision source link '" +
                                    link_name + "': no common ancestor with " +
                                    base_link_);
      }
      branch_joints->push_back(parent_joint);
      current_link = model_.getLink(parent_joint->parent_link_name);
      if (!current_link) {
        throw std::invalid_argument("collision source link '" + link_name +
                                    "': joint references missing parent: " +
                                    parent_joint->name);
      }
    }
    std::reverse(branch_joints->begin(), branch_joints->end());
    return current_link;
  }

  // No chain anchor: this is outside the configured base subtree, not an
  // attachment. Neither leg of the relative transform may contain motion.
  void PlaceExternalStatic(
      const std::string &link_name, const std::string &common_ancestor,
      const std::vector<urdf::JointSharedPtr> &branch_joints,
      CollisionGeometryDescription *placement) {
    Eigen::Matrix4d common_to_base = Eigen::Matrix4d::Identity();
    const auto depth = base_ancestor_depth_.at(common_ancestor);
    for (std::size_t index = 0; index < depth; ++index) {
      common_to_base =
          FixedJointOrigin(link_name, reverse_base_joints_[index]) *
          common_to_base;
    }
    Eigen::Matrix4d common_to_source = Eigen::Matrix4d::Identity();
    for (const auto &joint : branch_joints) {
      common_to_source = common_to_source * FixedJointOrigin(link_name, joint);
    }
    placement->static_obstacle = true;
    placement->world_transform = common_to_base.inverse() * common_to_source;
  }

  Eigen::Matrix4d FixedJointOrigin(const std::string &link_name,
                                   const urdf::JointSharedPtr &joint) {
    if (joint->type != urdf::Joint::FIXED) {
      throw std::invalid_argument(
          "unsupported external collision source link '" + link_name +
          "' relative to base '" + base_link_ + "': nonfixed joint '" +
          joint->name + "'");
    }
    attachment_models_.AddJoint(joint->name);
    return description_.attachment_joint_models.at(joint->name).origin;
  }

  void PlaceAttachment(const int anchor_index,
                       const std::vector<urdf::JointSharedPtr> &branch_joints,
                       CollisionGeometryDescription *placement) {
    placement->link_index = anchor_index;
    Eigen::Matrix4d anchor_to_source = Eigen::Matrix4d::Identity();
    std::size_t moving_count = 0;
    urdf::JointSharedPtr moving_joint;
    for (const auto &joint : branch_joints) {
      const double default_position = attachment_models_.AddJoint(joint->name);
      const auto &joint_model =
          description_.attachment_joint_models.at(joint->name);
      anchor_to_source = anchor_to_source * joint_model.origin *
                         AttachmentMotion(joint_model, default_position);
      if (joint->type != urdf::Joint::FIXED) {
        ++moving_count;
        moving_joint = joint;
      }
    }

    if (moving_count == 0 && !chain_link_moves_[anchor_index]) {
      placement->link_index = -1;
      placement->static_obstacle = true;
      placement->world_transform =
          base_to_rigid_chain_link_[anchor_index] * anchor_to_source;
      return;
    }
    placement->local_transform = anchor_to_source;
    placement->moving_attachment = moving_count != 0;
    if (moving_count == 1) {
      SetSingleMovingJointLayout(moving_joint, branch_joints, placement);
    }
    // For multiple moving joints, leave the legacy name empty and origin
    // identity. The complete default pose is diagnostic only; the ordered
    // path plus joint models is the authoritative future evaluator input.
  }

  // Keep the legacy single-moving layout, excluding the joint's motion (and
  // mimic offset). Live state is applied by the downstream node.
  void SetSingleMovingJointLayout(
      const urdf::JointSharedPtr &moving_joint,
      const std::vector<urdf::JointSharedPtr> &branch_joints,
      CollisionGeometryDescription *placement) const {
    placement->attachment_joint_name = moving_joint->name;
    placement->attachment_joint_type = NativeJointType(*moving_joint);
    placement->attachment_axis << moving_joint->axis.x, moving_joint->axis.y,
        moving_joint->axis.z;
    placement->local_transform = Eigen::Matrix4d::Identity();
    bool after_moving_joint = false;
    for (const auto &joint : branch_joints) {
      const auto &origin =
          description_.attachment_joint_models.at(joint->name).origin;
      if (after_moving_joint) {
        placement->local_transform = placement->local_transform * origin;
      } else {
        placement->attachment_joint_origin =
            placement->attachment_joint_origin * origin;
      }
      after_moving_joint = after_moving_joint || joint == moving_joint;
    }
  }

  const urdf::Model &model_;
  const std::string &base_link_;
  const std::vector<urdf::JointSharedPtr> joints_;
  const MeshFilenameResolver &mesh_filename_resolver_;
  ChainDescription description_;
  AttachmentModelBuilder attachment_models_;
  std::unordered_map<std::string, int> chain_index_by_name_;
  std::unordered_map<std::string, int> q_index_by_name_;
  std::vector<int> actuated_indices_;
  std::unordered_map<std::string, int> chain_link_indices_;
  std::vector<bool> chain_link_moves_;
  std::vector<Eigen::Matrix4d> base_to_rigid_chain_link_;
  std::unordered_map<std::string, std::size_t> base_ancestor_depth_;
  std::vector<urdf::JointSharedPtr> reverse_base_joints_;
};

ChainDescription BuildChainDescriptionFromModel(
    const urdf::Model &model, const std::string &base_link,
    const std::string &ee_link,
    const MeshFilenameResolver &mesh_filename_resolver) {
  return ChainDescriptionBuilder(model, base_link, ee_link,
                                 mesh_filename_resolver)
      .Build();
}

} // namespace

ChainDescription BuildChainDescription(
    const std::string &urdf_path, const std::string &base_link,
    const std::string &ee_link,
    const MeshFilenameResolver &mesh_filename_resolver) {
  urdf::Model model;
  if (!model.initFile(urdf_path)) {
    throw std::invalid_argument("failed to parse URDF: " + urdf_path);
  }
  if (!mesh_filename_resolver) {
    const auto urdf_directory =
        std::filesystem::canonical(urdf_path).parent_path();
    return BuildChainDescriptionFromModel(
        model, base_link, ee_link,
        [urdf_directory](const std::string &filename) {
          return ResolveMeshFilename(filename, urdf_directory);
        });
  }
  return BuildChainDescriptionFromModel(model, base_link, ee_link,
                                       mesh_filename_resolver);
}

ChainDescription BuildChainDescriptionFromXml(
    const std::string &urdf_xml, const std::string &base_link,
    const std::string &ee_link,
    const MeshFilenameResolver &mesh_filename_resolver) {
  urdf::Model model;
  if (!model.initString(urdf_xml)) {
    throw std::invalid_argument("failed to parse URDF XML");
  }
  return BuildChainDescriptionFromModel(model, base_link, ee_link,
                                       mesh_filename_resolver);
}

} // namespace policy_execution_guardrails::intel_peg