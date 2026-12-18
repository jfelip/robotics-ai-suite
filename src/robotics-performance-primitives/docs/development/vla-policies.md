# Vision-language-action (VLA) policies

RPP ships with the Pi0.5 vision-language-action runtime (`fr3_vla`) and its companion
`JointImpedanceController` (`franka_fr3_arm_controllers`). Use this guide to run Pi0.5 in
simulation or on real hardware, enable **Policy Execution Guardrails (PEG)** filtering, or
integrate a custom policy backend.

## Architecture

The Pi0.5 runtime (`pi05_leader_runtime`) acts as a joint-space leader for the 1 kHz
`JointImpedanceController` on the Franka FR3 arm:

```text
policy cameras (320x180 compressed PNG: /back_yp, /back_yn, /d405/d405)
joint states + gripper state
  └─> pi05_leader_runtime (OpenVINO / physicalai)
        ├─> optional PEG velocity filter (policy_execution_guardrails)
        ├─> /panda_umi/gello/joint_states ─> JointImpedanceController ─> FR3 arm
        └─> /panda_umi/franka_gripper/command/{position,effort}
```

- **Decoupled rates:** The runtime integrates policy joint velocities into a leader joint target
  published at `publish_rate`, decoupled from model inference latency so the 1 kHz impedance
  controller never sees a stale target.
- **PEG collision filtering:** With `peg_filter_enabled: true` (the default in
  `config/pi05_runtime.yaml`), policy joint velocities pass through
  **Policy Execution Guardrails (PEG)** before integration, enforcing ESDF obstacle clearance,
  static colliders, self-collision avoidance, and joint limits.
- **Dry-run mode.** Setting `dry_run: true` loads the model and runs live inference without
  commanding the arm or gripper.
- **Homing safety.** By default, `homing_bypass_peg: true` lets startup homing and `auto_complete`
  homing bypass PEG collision filtering.
  Before disabling `dry_run` on a physical robot, review the homing safety checklist in
  [Pi0.5 VLA deployment](../deployment/cli-and-runtime-reference.md#pi05-vla-deployment).

## Control services

The policy always starts disarmed. Control it with three `std_srvs/srv/Trigger` services:

| Service | Effect |
| --- | --- |
| `/fr3_vla_pi05_leader/get_status` | Passive status query (safe to call at any time) |
| `/fr3_vla_pi05_leader/start_inference` | Homes the arm, switches to `joint_impedance_controller`, and begins streaming policy targets |
| `/fr3_vla_pi05_leader/stop_inference` | Stops inference and switches the arm back to `arm_forward_velocity_controller` |

Ensure all other motion producers are disarmed and controller ownership is exclusive before
calling `start_inference`.

## Fine-tune and export a Pi0.5 model

This repository does not include fine-tuned Pi0.5 weights because exported FP16 OpenVINO IR
artifacts are about 6 GB and depend on each task and cell.
Use Intel OpenVINO's [`physicalai`](https://github.com/openvinotoolkit/physicalai) pipeline to
fine-tune a Pi0.5 policy on LeRobot demonstrations from the Panda UMI cell (in simulation or with
GELLO leader teleoperation) and export it to OpenVINO IR.

Match the observation and action contract in
[pi05_runtime.yaml](../../rpp/motion/fr3-vla/src/fr3_vla/config/pi05_runtime.yaml):

| Interface item       | Contract expected by `fr3_vla` (`pi05_leader_runtime`)                                                           |
| -------------------- | ---------------------------------------------------------------------------------------------------------------- |
| Control rate         | `15.0 Hz` (`fps: 15.0`)                                                                                          |
| Policy camera inputs | Three `320x180` RGB views: `back_yp`, `back_yn`, and wrist `d405/d405` (`/color/image_raw_c/compressed`)         |
| Proprioceptive state | 8-D vector `[q_0 .. q_6, gripper_norm]` (7 arm joint angles in rad plus normalized gripper width in `[0, 1]`)    |
| Policy action output | 10-step chunk of 8-D actions `[qdot_0 .. qdot_6, gripper]` (`action_mode: joint_velocity`; `0`=closed, `1`=open) |
| Language prompt      | Task string passed at inference, such as `"pick up the red cube and place in teal bowl"`                         |

Run `physicalai`'s OpenVINO export step to write the model and tokenizer into one directory on the
host that runs `fr3_vla`:

```text
<vla-model-dir>/
├── manifest.json
├── pi05.xml
├── pi05.bin
├── tokenizer.xml
└── tokenizer.bin
```

## Running with Docker Compose (`--profile vla`)

For container builds, `site.yaml` keys, profile rendering (`--profile vla` with `--profile full` or
`--profile simulation`), and safety flags (`dry_run`, `auto_complete`, `homing_bypass_peg`), see
[Pi0.5 VLA deployment](../deployment/cli-and-runtime-reference.md#pi05-vla-deployment).

## Running in a native ROS 2 workspace

In a native Ubuntu 24.04 ROS 2 Jazzy workspace:

1. Build the packages:

   ```bash
   colcon build --packages-select franka_fr3_arm_controllers fr3_vla
   ```

2. Create the isolated Python 3.12 inference environment with hash verification (OpenVINO 2026.1,
   required by `physicalai==0.1.1`):

   ```bash
   python3.12 -m venv ~/pi05-venv
   ~/pi05-venv/bin/pip install --require-hashes \
     -r rpp/motion/fr3-vla/requirements-pi05.lock
   ```

3. Run interactively in the native or [dual-machine simulated demo](../testing/dual-machine-demo.md).
   Omit `--vla-engage` to run in `dry_run` mode without moving the arm, or pass `--vla-engage` to
   enable live control when `vla_demo` starts from the RViz **Manipulation** panel or
   `/fr3_vla_pi05_leader/start_inference`:

   ```bash
   python3 ~/rpp-ws/src/robotics-performance-primitives/scripts/rpp_host_demo.py up --sim-host \
     --site ~/rpp-ws/site --workspace ~/rpp-ws \
     --vla-model /path/to/<vla-model-dir> \
     --vla-task "pick up the red cube and place in teal bowl" \
     --vla-engage
   ```

4. For automated live VLA validation in simulation, run `test_70_vla` as described in
   [integration tests](../testing/integration-tests.md#vla-manipulation-test_70_vla).

For package-level parameters, topics, and lockfile details, see
[rpp/motion/fr3-vla/README.md](../../rpp/motion/fr3-vla/README.md).
