# tabletop_manipulation

Generic tabletop **Task Props** scenes and **Task** plugins (`RppTask`) for bucket sorting and
object-into-bowl pick-and-place.

## Scene fragments

| File                                   | Contents                                                       |
| -------------------------------------- | -------------------------------------------------------------- |
| `config/tabletop_props_scene.yaml`     | Blue and black placement buckets, teal bowl, 2 apples, 2 bananas, 2 cups |
| `config/tabletop_vla_cube_scene.yaml`  | Includes `tabletop_props_scene.yaml` plus `red_cube`           |

## Task plugins

| Plugin                                      | Purpose                                                       |
| ------------------------------------------- | ------------------------------------------------------------- |
| `tabletop_manipulation.tasks:BucketSortTask` | Scores placing configured target objects inside a placement bucket |
| `tabletop_manipulation.tasks:CubeInBowlTask` | Scores picking `red_cube` (configurable) and placing it inside `teal_bowl` |

## Nodes, inputs, outputs, and parameters

Task plugins are executed by `rpp_env_core`'s `rpp_task_runner` node. Configure task parameters
under `task.params` in an Environment manifest.
