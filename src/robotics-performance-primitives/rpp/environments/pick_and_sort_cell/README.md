# pick_and_sort_cell

Fixed physical **Cell** for the pick-and-sort tabletop workspace, decoupled from any specific robot arm.

## Contents

| Asset                                 | Role                                                                |
| ------------------------------------- | ------------------------------------------------------------------- |
| `urdf/pick_and_sort_table.urdf`       | Worktable with visual mesh (`z = 0.0` top) and primitive box collider for PEG |
| `urdf/pole_with_cam*.xacro`           | Generates `urdf/pole_camera_{back_yn,front_yn,back_yp,front_yp}.urdf` |
| `urdf/apriltag_36h11_id{10,11}.urdf`  | Calibration AprilTags mounted on the table                          |
| `config/pick_and_sort_cell_scene.yaml` | Scene fragment: table, carpet floor, 4 movable 848x480 pole cameras, 2 AprilTags |

## Usage

Reference `pick_and_sort_cell/config/pick_and_sort_cell_scene.yaml` under `cell.scene` in any Environment
manifest launched via `generic_robot_description/launch/environment.launch.py`.

## Nodes, inputs, outputs, and parameters

This package provides static URDF and scene configuration assets only; it defines no ROS 2 nodes.
