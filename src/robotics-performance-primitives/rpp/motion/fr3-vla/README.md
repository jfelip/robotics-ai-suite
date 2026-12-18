# FR3 VLA

Run a Pi0.5 vision-language-action policy on the Franka FR3 arm of the Panda UMI robot.
The policy acts as the leader of a joint impedance controller, the same way a human GELLO
leader device drives the arm during teleoperated data collection: the runtime integrates
the policy's joint velocities into a leader joint target, and the 1 kHz
`JointImpedanceController` follows it. Gripper targets go directly to the continuous
gripper node of the robot.

| Package | Purpose |
| --- | --- |
| `fr3_vla` | The Pi0.5 runtime (`pi05_leader_runtime`): inference with physicalai and OpenVINO, leader target integration, direct gripper control, homing, FCI error recovery, an operator panel and the mode services. |
| `franka_fr3_arm_controllers` | The `franka_fr3_arm_controllers/JointImpedanceController` ros2_control plugin that follows the leader, and `joint_impedance_spawn.launch.py`, which loads it inactive into a running controller manager. Derived from Franka Robotics' package, see its [NOTICE](src/franka_fr3_arm_controllers/NOTICE). |

- Maintainer: Sebastian Moehrl (smoehrl@intel.com)
- License: Apache-2.0. See [LICENSE](LICENSE).
- Dependencies, with versions and licenses: [DEPENDENCIES.md](DEPENDENCIES.md).

## How the runtime drives the robot

```text
policy cameras (compressed 320x180) ─┐
joint states, gripper state ─────────┼─> pi05_leader_runtime ─> /panda_umi/gello/joint_states
                                     │      (Pi0.5 policy)        └─> JointImpedanceController -> FR3
                                     │                         ─> franka_gripper command/position, effort
                                     │                         ─> optional PEG filter of the joint velocities
mode orchestrator (services) ────────┘
```

- A real-motion start first commands full gripper width and waits for at least 99%
  opening (`gripper_open_threshold`), then homes the arm with a P law on
  `arm_forward_velocity_controller`, switches
  to `joint_impedance_controller` and publishes the integrated leader target at
  `publish_rate`, independent of the inference rate, so the controller never sees a stale
  leader.
- With `peg_filter_enabled: true` (the default of `config/pi05_runtime.yaml`), the policy's
  joint velocities go through the policy execution guardrails IK (`policy_execution_guardrails`)
  before they are integrated, for collision-aware motion.
- A stop request ends the run and switches the arm back to the velocity controller.
- Dry run (`dry_run`) loads the model and runs inference without commanding the arm or the
  gripper.

## Requirements

- ROS 2 Jazzy on Ubuntu 24.04, x86_64, Python 3.12.
- The robot stack of the RPP workspace, running:
  - the Panda UMI robot driver (`panda_umi_description`, `robot_driver_real.launch.py`),
    which provides `/panda_umi/joint_states`, the `arm_forward_velocity_controller` velocity
    shaping controller and the continuous gripper node `/panda_umi/franka_gripper`;
  - the joint impedance controller, loaded inactive with
    `ros2 launch franka_fr3_arm_controllers joint_impedance_spawn.launch.py`;
  - the policy cameras (`panda_umi_description`, `cameras.launch.py`), which publish
    `/back_yp`, `/back_yn` and `/d405/d405` `color/image_raw_c/compressed` as 320x180 PNG;
  - the IK (`generic_robot_description`, `robot_ik.launch.py`) when the PEG filter is on.
- An exported Pi0.5 model (OpenVINO IR and tokenizer) and the inference packages below.

## Install

Build the packages in a colcon workspace that has the RPP robot packages:

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select franka_fr3_arm_controllers fr3_vla
source install/setup.bash
```

Install the inference packages in a Python 3.12 environment, with hash verification:

```bash
python3.12 -m venv ~/pi05-venv
~/pi05-venv/bin/pip install --require-hashes -r requirements-pi05.lock
```

`requirements-pi05.in` lists the direct dependencies: physicalai 0.1.1 with OpenVINO and
OpenVINO tokenizers 2026.1, the CPU Torch wheel used only for the training-compatible image
resize, and OpenCV 4.13.0.92 (5.0.0.93 crashed in `imdecode` on the deployment target).
`setuptools` stays below 80 for colcon. The lock file was generated from it with
`uv pip compile --generate-hashes` for Python 3.12 on x86_64. These versions passed the
dependency checks, model and tokenizer loading and a CPU inference that produced a finite
`(10, 8)` action chunk; that is compatibility evidence, not a throughput or robot
acceptance result.

## Run

Copy [config/pi05_deployment.example.yaml](src/fr3_vla/config/pi05_deployment.example.yaml)
and [config/pi05_runtime.yaml](src/fr3_vla/config/pi05_runtime.yaml), set the model, the
task and the device, then start the runtime with the inference environment and ROS sourced:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
~/pi05-venv/bin/python "$(ros2 pkg prefix fr3_vla)/lib/fr3_vla/pi05_leader_runtime" \
  --deployment-config /etc/rpp/pi05_deployment.yaml
```

The deployment file is the only argument: command-line overrides are rejected when it is
given. Relative paths in it resolve beside the file.

| Deployment key | Required | Meaning |
| --- | --- | --- |
| `schema_version` | yes | `1`. |
| `runtime_config` | yes | Runtime YAML (`pi05_runtime.yaml`). |
| `model`, `task`, `device` | yes | Model directory, task prompt, OpenVINO device (`GPU`, `CPU`, ...). |
| `headless` | no, default `true` | Run without the operator panel, controlled by the mode services. |
| `dry_run` | no | Run inference without commanding the robot. |
| `duration_s` | no | Run duration; `0` runs until stopped or completion is detected. |
| `execution` | no | `async` (default) or `sync` inference. |
| `auto_complete` | no, default `true` | Stop and home when the pick-and-place completion detector fires; set `false` to disable. |
| `ready_timeout_s`, `latency_window_s`, `dump_dir` | no | Readiness timeout, latency statistics window, observation dump directory. |

Headless startup loads the model and waits, disarmed: it does not engage, home or command
the gripper until a start request arrives. Model load failures exit with a nonzero status.
Completion detection can trigger automatic homing after a real run. When using legacy CLI
arguments instead of a deployment file, use `--no-auto-complete` to disable it.

### Mode services

| Service (`std_srvs/Trigger`) | Effect |
| --- | --- |
| `/fr3_vla_pi05_leader/start_inference` | Engage, home and start the policy. |
| `/fr3_vla_pi05_leader/stop_inference` | Stop the policy and hand the arm back. |
| `/fr3_vla_pi05_leader/get_status` | JSON status: `state`, `running`, `publishing`, `homing`, the model, run and gripper errors and the last event. |

The RPP operator UI's Run VLA action calls `start_inference`; Cancel requests
`stop_inference` and monitors status until the runtime reports idle. A stop cancels
startup/homing as well as running inference without requesting another home or
opening the gripper. The current mode orchestrator has no `vla_demo` mode.

### Operator panel

Without `headless`, the runtime shows a terminal panel with the camera, arm and gripper
readiness, the inference latency and rate and the step counts. Keys: `r` or Enter start,
`e` or Space stop, `p` pause, `h` home, `g` open the gripper, `f` recover the FCI, `t` edit
the task, `d` edit the duration, `a` toggle auto-home, `i` dump the current observation,
`+`/`-` change the request threshold, `]`/`[` change the speed scale, `q` quit.

### Runtime configuration

`config/pi05_runtime.yaml` holds the tunables (rates, speed scale, action mode and position
encoding, completion detection, homing, the PEG filter, image size and resize, gripper
thresholds, joint limits) and the robot interface names (topics, services, controllers,
the FCI recovery action and the hardware component). Every robot interface name is
required; the shipped file has the Panda UMI values.

The policy actions are `[qdot(7), gripper]` in the default `joint_velocity` action mode, or
joint setpoints in `joint_position` mode, which are slew-limited at `qdot_max`. Joint
velocity actions are scaled by `speed_scale` and integrated without a per-joint clamp; the
integrated target is kept inside `position_min` and `position_max`.

### Direct gripper contract

- The policy's gripper output is normalized: 0 is closed, 1 is open.
- At or below `grasp_threshold` (0.5) the runtime requests a force grasp; at or above
  `release_threshold` (0.6) it returns to position control. Targets in between keep the
  current mode.
- The position command is `target * max_width` metres, with the maximum width reported by
  the gripper. The grasp force is 35 N by default; the gripper node enforces its own force
  and speed limits.
- Position and effort commands are `std_msgs/Float64`; feedback is
  `franka_continuous_gripper_msgs/GripperState`. Widths down to -1 mm (the closed-jaw
  measurement tolerance) are accepted and the normalized observation is clipped to
  [0, 1]. Non-finite values, a non-positive maximum width, widths below -1 mm and widths
  above the maximum invalidate the feedback.
- Commands refresh at 20 Hz while the runtime owns the gripper. A policy target older than
  0.25 s or feedback older than 0.5 s latches a fault, stops the output and requires an
  explicit activation. Only a newly dequeued action renews the gripper target, so an
  empty action queue lets the target watchdog expire.
- A pause keeps the grasp while fresh feedback keeps arriving.
- Stop and handoff do not home or open the jaws: the runtime stops refreshing and waits
  for the acknowledgement of the gripper node's `~/stop` service. Without that service it
  sends a zero-effort stop and reports a failure. Stop requests are asynchronous; check
  `get_status` for completion. A failed or pending stop blocks new gripper ownership.
  Stopping may release an object held under force.
- An explicit home opens the gripper and waits for open feedback before moving the arm.
  An explicit FCI recovery does not restart the policy.
- In a dry run, no arm, gripper or gripper-stop command is sent.
- The runtime refuses to take the gripper when a separate `franka_gripper_client` node is
  running, so that two clients never command it.
- After a successful run the runtime can home the arm (auto-home); a gripper fault does not
  trigger it.

## franka_fr3_arm_controllers

`franka_fr3_arm_controllers/JointImpedanceController` commands the FR3 joint torques with a
joint impedance law towards the latest leader joint positions (`sensor_msgs/JointState` on
its `gello_topic` parameter). It holds the activation pose until the first leader target
arrives, then moves smoothly to it, and it holds the last target when the leader becomes
invalid. Its gains and limits come from the controller manager configuration of the robot
(`panda_umi_description/config/fr3_controllers.yaml` in the RPP stack).

```bash
ros2 launch franka_fr3_arm_controllers joint_impedance_spawn.launch.py robot_ns:=panda_umi
```

loads it inactive into `/<robot_ns>/controller_manager`; the Pi0.5 runtime activates it for
a run.

## Developing

Follow the RPP coding guidelines: PEP 8 with 100-column lines (flake8 and ruff), C++17 with
no compiler warnings, an SPDX header in every file, and cyclomatic complexity at most 15
per function (radon and lizard). The repository ships no tests.
