<!-- Copyright (c) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Dependencies: online-camera-calibration

This file lists the package of this repository and the dependencies its `package.xml`
declares, with the version each was verified with and its license. Verified with ROS 2
Jazzy on Ubuntu 24.04.5 (noble), in the RPP `rpp-dev` image with `ros-jazzy-apriltag`.

## Packages in this repository

| Package                   | Version | License    |
| ------------------------- | ------- | ---------- |
| online_camera_calibration | 0.1.0   | Apache-2.0 |

## ROS 2 packages

Installed from the ROS 2 Jazzy binary packages (`ros-jazzy-*`).

| Dependency         | Version | License      | Used by                                          |
| ------------------ | ------- | ------------ | ------------------------------------------------ |
| apriltag           | 3.4.5   | BSD-2-Clause | tag detection and pose estimation (core library) |
| diagnostic_msgs    | 5.3.8   | Apache-2.0   | status topic                                     |
| geometry_msgs      | 5.3.8   | Apache-2.0   | transforms                                       |
| rclcpp             | 28.1.22 | Apache-2.0   | node                                             |
| sensor_msgs        | 5.3.8   | Apache-2.0   | image and CameraInfo input, overlay output       |
| std_msgs           | 5.3.8   | Apache-2.0   | message headers                                  |
| std_srvs           | 5.3.8   | Apache-2.0   | `set_enabled` service                            |
| tf2                | 0.36.23 | BSD-3-Clause | TF lookups                                       |
| tf2_msgs           | 0.36.23 | BSD-3-Clause | accepted and observation transforms              |
| tf2_ros            | 0.36.23 | BSD-3-Clause | camera link to optical frame lookup              |
| visualization_msgs | 5.3.8   | Apache-2.0   | reference tag markers                            |
| yaml_cpp_vendor    | 9.0.1   | Apache-2.0   | provides yaml-cpp to ROS packages                |
| ament_index_python | 1.8.4   | Apache-2.0   | launch files                                     |
| launch             | 3.4.12  | Apache-2.0   | launch files                                     |
| launch_ros         | 0.26.13 | Apache-2.0   | launch files                                     |
| rviz2              | 14.1.24 | BSD-3-Clause | view launch (optional at run time)               |

`ament_cmake` (2.5.6, Apache-2.0) is the build type of the package, provided by the ROS 2
tooling.

## RPP workspace packages

Built from source in the RPP workspace (`src/`), not installed from binaries.

| Dependency      | Version | License    | Used by                                                |
| --------------- | ------- | ---------- | ------------------------------------------------------ |
| rpp_camera_msgs | 0.1.0   | Apache-2.0 | `SharedMemoryFrame`, `SharedMemoryRegion` (`shm` mode) |
| rpp_camera_shm  | 0.1.0   | Apache-2.0 | SHM frame subscriber (`shm` mode)                      |

## System packages

| Dependency               | Ubuntu package and version           | License    | Used by                                 |
| ------------------------ | ------------------------------------ | ---------- | --------------------------------------- |
| Eigen (`eigen`)          | libeigen3-dev 3.4.0-4build0.1        | MPL-2.0    | poses and fusion (public headers)       |
| OpenCV (`libopencv-dev`) | libopencv-dev 4.6.0+dfsg-13.1ubuntu1 | Apache-2.0 | image conversion, undistortion, overlay |
| yaml-cpp                 | libyaml-cpp-dev 0.8.0+dfsg-6build1   | MIT        | configuration and revision files        |
| PyYAML (`python3-yaml`)  | python3-yaml 6.0.1-2build2           | MIT        | view launch                             |

## License summary

| License      | Dependencies |
| ------------ | ------------ |
| Apache-2.0   | 14           |
| BSD-3-Clause | 4            |
| BSD-2-Clause | 1            |
| MIT          | 2            |
| MPL-2.0      | 1            |
