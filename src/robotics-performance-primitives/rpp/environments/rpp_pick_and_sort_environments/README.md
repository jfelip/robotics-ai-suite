# rpp_pick_and_sort_environments

Reference modular **Environment** manifests composing `pick_and_sort_cell`,
robot-only `panda_umi_description`, and `tabletop_manipulation`.

## Environments

| Manifest                                    | Cell                 | Robot                   | Task                                         |
| ------------------------------------------- | -------------------- | ----------------------- | -------------------------------------------- |
| `config/pick_and_sort_panda.yaml`           | `pick_and_sort_cell` | `panda_umi_description` | `tabletop_manipulation.tasks:BucketSortTask` |
| `config/pick_and_sort_panda_vla_cube.yaml`  | `pick_and_sort_cell` | `panda_umi_description` | `tabletop_manipulation.tasks:CubeInBowlTask` |

## Usage

```bash
ros2 launch generic_robot_description environment.launch.py \
  env_config:=rpp_pick_and_sort_environments/config/pick_and_sort_panda.yaml
```

## Nodes, inputs, outputs, and parameters

This package provides Environment manifest files only; it defines no ROS 2 nodes.
