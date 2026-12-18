# `semantic_vision_core`

Standalone, ROS-free C++17 library for OpenVINO YOLO26-seg instance segmentation, per-camera
semantic surflet geometry, multiview association, and 3D object tracking.

- **Maintainer:** David I. Gonzalez Aguirre (`david.i.gonzalez.aguirre@intel.com`)
- **License:** Apache-2.0
- **Version:** 0.1.0

## Libraries and exported CMake targets

Installing `semantic_vision_core` exports `semantic_vision_coreConfig.cmake` with the following
`semantic_vision::` targets:

| Target                            | Responsibility                                                                          |
| --------------------------------- | --------------------------------------------------------------------------------------- |
| `semantic_vision::yolo26_core`    | OpenVINO runtime/session, YOLO26-seg decode/mask/ROI, class manifest, surflet geometry  |
| `semantic_vision::multiview_core` | Surflet cohort assembly, E03 clique association, 3D object hypotheses, object tracking  |

## Dependencies

| Dependency | Version  | Required | License    |
| ---------- | -------- | -------- | ---------- |
| CMake      | >= 3.16  | Build    | BSD-3-Clause |
| OpenVINO   | >= 2026.2 | Required | Apache-2.0 |
| OpenCV     | >= 4.6   | Required | Apache-2.0 |
| OpenSSL    | >= 3.0   | Required | Apache-2.0 |
| Qhull      | >= 2020.2 | Required | Qhull      |
| GTest      | >= 1.14  | Tests    | BSD-3-Clause |

## Standalone build and test

`semantic_vision_core` has no ROS 2 dependency and can be built directly with CMake:

```bash
cmake -S semantic_vision_core -B build/semantic_vision_core \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON \
  -DOpenVINO_DIR=/opt/openvino/lib/python3.12/site-packages/openvino/cmake
cmake --build build/semantic_vision_core -j
ctest --test-dir build/semantic_vision_core --output-on-failure
cmake --install build/semantic_vision_core --prefix /opt/semantic_vision
```

Model-dependent unit tests (`test_session`, `test_yolo26_pipeline`) read
`SEMANTIC_VISION_MODELS_DIR` if set and automatically skip when no OpenVINO YOLO26 artifacts are
provisioned.

See [../../../../GLOSSARY.md](../../../../GLOSSARY.md) for canonical domain terms.
