<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Dependencies: `tsdf_easd_mc_cpu`

This file lists the packages in this component, their external dependencies (from `package.xml`
and `CMakeLists.txt`), versions, and licenses. ROS 2 Jazzy supplies the versions for standard ROS
packages.

## Packages in this component

| Package          | Version | License    |
| ---------------- | ------- | ---------- |
| `tsdf_esdf_cpu`  | 0.1.0   | Apache-2.0 |
| `tsdf_esdf_msgs` | 0.1.0   | Apache-2.0 |
| `tsdf_esdf_ros`  | 0.1.0   | Apache-2.0 |

## External dependencies

| Dependency                   | Kind           | Version      | License       | Declared in                                      | Notes                                                                    |
| ---------------------------- | -------------- | ------------ | ------------- | ------------------------------------------------ | ------------------------------------------------------------------------ |
| `Eigen3` (`eigen`)           | upstream       | >= 3.3       | MPL-2.0       | `tsdf_esdf_cpu` CMakeLists.txt, package.xml      | Required core math library                                               |
| `yaml-cpp`                   | upstream       | >= 0.7 (0.8) | MIT           | `tsdf_esdf_ros` CMakeLists.txt, package.xml      | Style manifest parser for `tsdf_esdf_field_visualizer`                   |
| `ament_cmake`                | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_msgs`, `tsdf_esdf_ros`                | Build system                                                             |
| `ament_cmake_gtest`          | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_ros` (test)                           | C++ unit tests                                                           |
| `ament_cmake_clang_format`   | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_ros` (test)                           | C++ style linter                                                         |
| `ament_cmake_flake8`         | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_ros` (test)                           | Python style linter                                                      |
| `ament_cmake_lint_cmake`     | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_msgs`, `tsdf_esdf_ros` (test)         | CMake style linter                                                       |
| `ament_cmake_pep257`         | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_ros` (test)                           | Python docstring linter                                                  |
| `ament_cmake_xmllint`        | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_msgs`, `tsdf_esdf_ros` (test)         | XML schema linter                                                        |
| `builtin_interfaces`         | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_msgs`                                 | Time stamps                                                              |
| `geometry_msgs`              | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_msgs`, `tsdf_esdf_ros`                | Points, vectors, transforms                                              |
| `image_transport`            | ROS 2 package  | Jazzy        | BSD-3-Clause  | `tsdf_esdf_ros`                                  | Compressed depth transport subscription                                  |
| `launch`                     | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_ros` (exec)                           | Launch files                                                             |
| `launch_ros`                 | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_ros` (exec)                           | Launch files                                                             |
| `rclcpp`                     | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_ros`                                  | ROS 2 C++ client library                                                 |
| `robot_geometry_mask_msgs`   | RPP monorepo   | 0.1.0        | Apache-2.0    | `tsdf_esdf_ros`                                  | `rpp/perception/robot-geometry-filter/robot_geometry_mask_msgs`          |
| `rosidl_default_generators`  | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_msgs`                                 | Message/service generation                                               |
| `rosidl_default_runtime`     | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_msgs`, `tsdf_esdf_ros` (exec)         | Message/service runtime                                                  |
| `rpp_camera_msgs`            | RPP monorepo   | 0.1.0        | Apache-2.0    | `tsdf_esdf_ros`                                  | `rpp/infra/camera-shm/rpp_camera_msgs`                                   |
| `rpp_camera_shm`             | RPP monorepo   | 0.1.0        | Apache-2.0    | `tsdf_esdf_ros`                                  | `rpp/infra/camera-shm/rpp_camera_shm`                                    |
| `rpp_robot_geometry_mask`    | RPP monorepo   | 0.1.0        | Apache-2.0    | `tsdf_esdf_ros` (exec)                           | `rpp/perception/robot-geometry-filter/rpp_robot_geometry_mask`           |
| `rviz2`                      | ROS 2 package  | Jazzy        | BSD-3-Clause  | `tsdf_esdf_ros` (exec)                           | Optional RViz display                                                    |
| `sensor_msgs`                | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_ros`                                  | Depth images, `CameraInfo`, `PointCloud2`                                |
| `std_msgs`                   | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_ros`                                  | Headers and health topics                                                |
| `std_srvs`                   | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_ros`                                  | `Trigger` reconnect service                                              |
| `tf2_ros`                    | ROS 2 package  | Jazzy        | BSD-3-Clause  | `tsdf_esdf_ros`                                  | Camera-to-grid transforms                                                |
| `visualization_msgs`         | ROS 2 package  | Jazzy        | Apache-2.0    | `tsdf_esdf_ros`                                  | RViz `Marker` layers                                                     |
| `xacro`                      | ROS 2 package  | Jazzy        | BSD-3-Clause  | `tsdf_esdf_ros` (exec)                           | Expands caller-supplied robot xacro for optional robot geometry masking  |

## License summary

| License      | Dependencies |
| ------------ | ------------ |
| Apache-2.0   | 22           |
| BSD-3-Clause | 4            |
| MIT          | 1            |
| MPL-2.0      | 1            |

Unresolved entries: 0.
