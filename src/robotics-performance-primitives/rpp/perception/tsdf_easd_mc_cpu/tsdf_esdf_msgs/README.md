# `tsdf_esdf_msgs`

Bounded ROS 2 message and service definitions for the multi-camera TSDF/ESDF perception pipeline.

- **Maintainer:** David I. Gonzalez Aguirre (`david.i.gonzalez.aguirre@intel.com`)
- **License:** Apache-2.0
- **Version:** 0.1.0

## Messages

| Message                 | Purpose                                                                 |
| ----------------------- | ----------------------------------------------------------------------- |
| `GridMetadata.msg`      | Grid dimensions, voxel size, origin, frame ID, and configuration IDs    |
| `CameraCalibration.msg` | Camera intrinsics, distortion coefficients, frames, and calibration ID  |
| `ImagePayload.msg`      | Owned-copy bounded depth image payload with capture provenance          |
| `CameraObservation.msg` | Paired depth image, calibration version, and capture-time TF transform  |
| `CaptureProvenance.msg` | Provider identity, capture epoch/sequence, and source timestamp bounds  |
| `SnapshotManifest.msg`  | Immutable synchronized multi-camera capture emitted by Process 0        |
| `TsdfProduct.msg`       | Immutable dense TSDF grid (values, weights, flags, mask provenance)     |
| `EsdfProduct.msg`       | Immutable dense ESDF grid (distances, flags, source TSDF sequence)      |
| `MeshProduct.msg`       | Extracted triangle-soup surface mesh with source TSDF/ESDF provenance   |

## Services

| Service         | Purpose                                                                    |
| --------------- | -------------------------------------------------------------------------- |
| `QueryEsdf.srv` | Query distance, gradient, and validity status at a point in the grid frame |

## Dependencies

| Dependency                  | Kind  | License    |
| --------------------------- | ----- | ---------- |
| `ament_cmake`               | ROS 2 | Apache-2.0 |
| `builtin_interfaces`        | ROS 2 | Apache-2.0 |
| `geometry_msgs`             | ROS 2 | Apache-2.0 |
| `rosidl_default_generators` | ROS 2 | Apache-2.0 |
| `rosidl_default_runtime`    | ROS 2 | Apache-2.0 |

## Build and test

```bash
colcon build --packages-select tsdf_esdf_msgs
colcon test --packages-select tsdf_esdf_msgs
colcon test-result --verbose
```
