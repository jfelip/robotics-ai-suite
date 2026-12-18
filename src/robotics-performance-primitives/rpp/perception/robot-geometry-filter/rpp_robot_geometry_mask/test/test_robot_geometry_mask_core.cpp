// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cstddef>
#include <string>
#include <unordered_map>

#include "rpp_robot_geometry_mask/robot_collision_model.hpp"
#include "rpp_robot_geometry_mask/voxel_mask_rasterizer.hpp"

namespace rpp_robot_geometry_mask
{
namespace
{

constexpr char kBranchedUrdf[] = R"(
<robot name="mask_test">
  <link name="world"/>
  <link name="robot_base">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
  <joint name="robot_mount" type="fixed">
    <parent link="world"/><child link="robot_base"/>
  </joint>
  <link name="left_finger">
    <collision><geometry><box size="0.4 0.4 0.4"/></geometry></collision>
  </link>
  <joint name="finger_joint" type="prismatic">
    <parent link="robot_base"/><child link="left_finger"/>
    <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
  <link name="right_finger">
    <collision><geometry><box size="0.4 0.4 0.4"/></geometry></collision>
  </link>
  <joint name="finger_mimic" type="prismatic">
    <parent link="robot_base"/><child link="right_finger"/>
    <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
    <mimic joint="finger_joint" multiplier="-1" offset="0"/>
  </joint>
  <link name="environment">
    <collision><geometry><box size="10 10 10"/></geometry></collision>
  </link>
  <joint name="environment_joint" type="fixed">
    <parent link="world"/><child link="environment"/>
  </joint>
</robot>)";

constexpr char kBoxUrdf[] = R"(
<robot name="box_test">
  <link name="box">
    <collision><geometry><box size="0.12 0.08 0.05"/></geometry></collision>
  </link>
</robot>)";

const CollisionBody & body_for_link(
  const RobotCollisionModel & model, const std::string & link_name)
{
  const auto & bodies = model.collision_bodies();
  const auto found = std::find_if(
    bodies.begin(), bodies.end(),
    [&link_name](const CollisionBody & body) { return body.link_name == link_name; });
  EXPECT_NE(found, bodies.end());
  return *found;
}

bool bit_is_set(const RasterizedMask & mask, const std::size_t index)
{
  return (mask.data[index >> 3] & static_cast<uint8_t>(1U << (index & 7U))) != 0U;
}

TEST(RobotCollisionModel, SelectsModelAndAppliesMimicJoint)
{
  RobotCollisionModel model(kBranchedUrdf, "robot_base", 0.0);
  ASSERT_EQ(model.collision_bodies().size(), 4U);
  ASSERT_EQ(model.required_joint_names().size(), 1U);
  EXPECT_EQ(model.required_joint_names().front(), "finger_joint");
  EXPECT_EQ(body_for_link(model, "environment").link_name, "environment");

  model.update({{"finger_joint", 0.75}});
  EXPECT_NEAR(body_for_link(model, "left_finger").body->getPose().translation().x(), 0.75, 1e-12);
  EXPECT_NEAR(body_for_link(model, "right_finger").body->getPose().translation().x(), -0.75, 1e-12);
}

TEST(VoxelMaskRasterizer, ProducesXFastestPackedMask)
{
  RobotCollisionModel model(kBranchedUrdf, "robot_base", 0.25);
  const VoxelGrid grid{8U, 4U, 4U, -2.0, -1.0, -1.0, 0.5};
  const VoxelMaskRasterizer rasterizer(grid, model.collision_bodies(), 0.25);
  model.update({{"finger_joint", 1.25}});

  const RasterizedMask mask = rasterizer.rasterize(model.collision_bodies());
  EXPECT_EQ(mask.data.size(), 16U);
  EXPECT_GT(mask.occupied_count, 64U);
  EXPECT_TRUE(bit_is_set(mask, 1U * 4U * 8U + 1U * 8U + 3U));
  EXPECT_TRUE(bit_is_set(mask, 1U * 4U * 8U + 1U * 8U + 6U));
  EXPECT_TRUE(bit_is_set(mask, 1U * 4U * 8U + 1U * 8U + 1U));
}

TEST(VoxelMaskRasterizer, ConservativelyCoversRotatedCollisionGeometry)
{
  RobotCollisionModel model(kBoxUrdf, "box", 0.004375);
  const VoxelGrid grid{64U, 64U, 64U, -0.14, -0.14, -0.14, 0.004375};
  const VoxelMaskRasterizer rasterizer(grid, model.collision_bodies(), 0.01);
  EXPECT_EQ(rasterizer.splat_radius(), 2U);
  const Eigen::Vector3d origin(grid.origin_x, grid.origin_y, grid.origin_z);
  const std::array<Eigen::Vector3d, 3> poses{
    Eigen::Vector3d::Zero(), Eigen::Vector3d(0.31, 0.47, 0.73), Eigen::Vector3d(-0.52, 0.19, 1.11)};
  for (const Eigen::Vector3d & angles : poses) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = (Eigen::AngleAxisd(angles.z(), Eigen::Vector3d::UnitZ()) *
                     Eigen::AngleAxisd(angles.y(), Eigen::Vector3d::UnitY()) *
                     Eigen::AngleAxisd(angles.x(), Eigen::Vector3d::UnitX()))
                      .toRotationMatrix();
    pose.translation() = Eigen::Vector3d(0.013, -0.017, 0.009);
    model.collision_bodies().front().body->setPose(pose);

    const RasterizedMask mask = rasterizer.rasterize(model.collision_bodies());
    std::size_t exact_occupied_count = 0U;
    for (std::size_t z = 0; z < grid.size_z; ++z) {
      for (std::size_t y = 0; y < grid.size_y; ++y) {
        for (std::size_t x = 0; x < grid.size_x; ++x) {
          const Eigen::Vector3d center =
            origin + grid.voxel_size * Eigen::Vector3d(
                                         static_cast<double>(x) + 0.5, static_cast<double>(y) + 0.5,
                                         static_cast<double>(z) + 0.5);
          if (model.collision_bodies().front().body->containsPoint(center)) {
            ++exact_occupied_count;
            const std::size_t index = z * grid.size_y * grid.size_x + y * grid.size_x + x;
            EXPECT_TRUE(bit_is_set(mask, index));
          }
        }
      }
    }
    EXPECT_GT(exact_occupied_count, 0U);
    EXPECT_GE(mask.occupied_count, exact_occupied_count);
  }
}

TEST(RobotCollisionModel, RejectsMissingRequiredJoint)
{
  RobotCollisionModel model(kBranchedUrdf, "robot_base", 0.0);
  EXPECT_THROW(model.update({}), std::invalid_argument);
}

}  // namespace
}  // namespace rpp_robot_geometry_mask