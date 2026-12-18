# `semantic_vision_msgs`

ROS 2 message definitions for the multi-camera semantic perception pipeline covering 2D vision
instances, per-camera semantic surflets, multiview object hypotheses, and 3D object tracks.

- **Maintainer:** David I. Gonzalez Aguirre (`david.i.gonzalez.aguirre@intel.com`)
- **License:** Apache-2.0
- **Version:** 0.1.0

## Messages

| Message                            | Purpose                                                                      |
| ---------------------------------- | ---------------------------------------------------------------------------- |
| `VisionInstance.msg`               | Single-camera 2D semantic segmentation instance (class, box, mask, score)    |
| `VisionInstanceArray.msg`          | Per-frame batch of vision instances with inference metadata and timings      |
| `SemanticSurflet.msg`              | Per-camera 3D surface observation with ROI support-state and depth patches   |
| `SemanticSurfletArray.msg`         | Per-camera batch of semantic surflets with camera info and geometry config   |
| `MultiviewSurfletRef.msg`          | Provenance reference linking a fused object to a contributing camera surflet |
| `MultiviewObjectHypothesis.msg`    | Single-cycle 3D object estimate with centroid, PCA frame, AABB, and OBB      |
| `MultiviewObjectHypothesisArray.msg` | Frame of multiview object hypotheses for one surflet cohort                |
| `MultiviewObjectTrack.msg`         | Temporally tracked 3D object (`TENTATIVE`, `CONFIRMED`, or `COASTING`)       |
| `MultiviewObjectTrackArray.msg`    | Active 3D object tracks published for downstream manipulation consumers      |

## Dependencies

| Dependency                  | Kind  | License    |
| --------------------------- | ----- | ---------- |
| `ament_cmake`               | ROS 2 | Apache-2.0 |
| `builtin_interfaces`        | ROS 2 | Apache-2.0 |
| `geometry_msgs`             | ROS 2 | Apache-2.0 |
| `rosidl_default_generators` | ROS 2 | Apache-2.0 |
| `rosidl_default_runtime`    | ROS 2 | Apache-2.0 |
| `sensor_msgs`               | ROS 2 | Apache-2.0 |
| `std_msgs`                  | ROS 2 | Apache-2.0 |

## Build and test

```bash
colcon build --packages-select semantic_vision_msgs
colcon test --packages-select semantic_vision_msgs
colcon test-result --verbose
```

See [../../../../GLOSSARY.md](../../../../GLOSSARY.md) for canonical domain terms.
