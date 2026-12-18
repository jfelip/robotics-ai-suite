# rpp_env_core

Core Python `TaskInterface` plugin API and ROS 2 `rpp_task_runner` node for modular RPP
Environments.

## Nodes

- `rpp_task_runner`: Loads a Python `TaskInterface` plugin (`module:ClassName`), executes reset
  randomization against `physics_sim` services, evaluates `/simulation_state` and force/torque
  wrenches, and publishes task progress and scores.

## Topics and services

| Interface                        | Type                                     | Direction  |
| -------------------------------- | ---------------------------------------- | ---------- |
| `/<sim_prefix>/simulation_state` | `physics_sim_interfaces/SimulationState` | Subscriber |
| `/task/reset`                    | `std_srvs/Trigger`                       | Service    |
| `/task/status`                   | `std_msgs/String` (JSON)                 | Publisher  |
| `/task/score`                    | `std_msgs/Float64`                       | Publisher  |

## Parameters

| Parameter          | Default          | Description                                      |
| ------------------ | ---------------- | ------------------------------------------------ |
| `task_plugin`      | `""`             | Python plugin spec `"package.module:ClassName"`. |
| `task_params_json` | `"{}"`           | JSON-encoded task configuration dictionary.      |
| `sim_prefix`       | `"physics_sim"`  | Simulation topic/service prefix.                 |
| `robot_name`       | `""`             | Active robot name in the environment.            |
| `eval_rate_hz`     | `10.0`           | Evaluation and publishing rate in Hz.            |
