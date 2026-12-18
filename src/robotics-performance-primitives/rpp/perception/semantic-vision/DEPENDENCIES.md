# Dependencies

External dependencies declared by the three packages in `rpp/perception/semantic-vision`:
`semantic_vision_core`, `semantic_vision_msgs`, and `semantic_vision_ros`.

## System and C++ libraries

| Dependency | Version  | Used by                                      | License      |
| ---------- | -------- | -------------------------------------------- | ------------ |
| CMake      | >= 3.16  | All packages                                 | BSD-3-Clause |
| OpenVINO   | 2026.2.1 | `semantic_vision_core`, `semantic_vision_ros` | Apache-2.0   |
| OpenCV     | >= 4.6   | `semantic_vision_core`, `semantic_vision_ros` | Apache-2.0   |
| OpenSSL    | >= 3.0   | `semantic_vision_core`                       | Apache-2.0   |
| Qhull      | >= 2020.2 | `semantic_vision_core`                      | Qhull        |
| GTest      | >= 1.14  | Unit tests (`BUILD_TESTING=ON`)              | BSD-3-Clause |

## ROS 2 Jazzy packages

| Package                                        | Used by                                       | License      |
| ---------------------------------------------- | --------------------------------------------- | ------------ |
| `ament_cmake`                                  | `semantic_vision_msgs`, `semantic_vision_ros` | Apache-2.0   |
| `rosidl_default_generators`, `rosidl_default_runtime` | `semantic_vision_msgs`                 | Apache-2.0   |
| `builtin_interfaces`, `geometry_msgs`, `sensor_msgs`, `std_msgs`, `std_srvs`, `visualization_msgs` | `semantic_vision_msgs`, `semantic_vision_ros` | Apache-2.0 |
| `rclcpp`, `rcl_interfaces`                     | `semantic_vision_ros`                         | Apache-2.0   |
| `cv_bridge`, `image_transport`                 | `semantic_vision_ros`                         | BSD-3-Clause |
| `tf2_ros`                                      | `semantic_vision_ros`                         | BSD-3-Clause |
| `ament_index_python`, `launch`, `launch_ros`   | `semantic_vision_ros`                         | Apache-2.0   |
| `rviz2`                                        | `semantic_vision_ros` (optional viewer)       | BSD-3-Clause |
| `python3-yaml`                                 | `semantic_vision_ros`                         | MIT          |
| `ament_cmake_clang_format`, `ament_cmake_flake8`, `ament_cmake_gtest`, `ament_cmake_lint_cmake`, `ament_cmake_pep257`, `ament_cmake_xmllint` | Tests and linters | Apache-2.0 |

## Workspace RPP packages

| Package           | Repository             | Used by               | License    |
| ----------------- | ---------------------- | --------------------- | ---------- |
| `rpp_camera_msgs` | `rpp/infra/camera-shm` | `semantic_vision_ros` | Apache-2.0 |
| `rpp_camera_shm`  | `rpp/infra/camera-shm` | `semantic_vision_ros` | Apache-2.0 |

## Optional model-generation toolchain

Used offline when generating OpenVINO IR models from pinned checkpoints. Exact versions are pinned
in [models/model_generation.requirements.txt](models/model_generation.requirements.txt) and
[models/yolo26_sources.lock.json](models/yolo26_sources.lock.json).

| Package / Asset     | Version  | Purpose                              | License    |
| ------------------- | -------- | ------------------------------------ | ---------- |
| `torch`             | 2.13.0   | Checkpoint export to ONNX/OpenVINO   | BSD-3-Clause |
| `torchvision`       | 0.28.0   | Model export support                 | BSD-3-Clause |
| `ultralytics`       | 8.4.9    | YOLO26-seg export                    | AGPL-3.0   |
| `openvino`          | 2026.2.1 | OpenVINO IR export and verification  | Apache-2.0 |
| YOLO26 checkpoints  | Pinned   | Opt-in runtime weights (not in Git)  | AGPL-3.0   |
