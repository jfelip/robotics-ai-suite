# ROS workspace

Use this guide to build and run RPP directly inside an Ubuntu 24.04 ROS 2 Jazzy workspace without
the dev container or site files.
The steps work in both new and existing workspaces.

All first-party RPP packages live under `rpp/`.
External upstream ROS 2 dependencies are pinned in
[runtime.sources.yaml](../../deployment/runtime.sources.yaml) and imported into `rpp/third_party/`
on demand with `python3 -m deployment.render.repo_manifests`.

## Prerequisites

Install ROS 2 Jazzy and the workspace tools before you start:

- Ubuntu 24.04 with ROS 2 Jazzy installed at `/opt/ros/jazzy`.
- Standard ROS 2 workspace tools:

  ```bash
  sudo apt install git git-lfs python3-venv python3-pip \
      python3-colcon-common-extensions python3-rosdep python3-vcstool
  git lfs install
  ```

- A ROS 2 workspace directory such as `~/ros2_ws` or `~/rpp-ws` (a partial clone of
  `robotics-ai-suite` places RPP directly under `<ws>/src/robotics-performance-primitives`).
- A normal user with `sudo` access for `rosdep` and the DDS socket buffer setting.
- For host-native OpenVINO, Intel GPU, and Intel NPU drivers, follow the
  [host accelerators guide](host-accelerators.md).

## 1. Clone RPP into your workspace

Clone only RPP from `robotics-ai-suite` using a partial sparse checkout directly into your
workspace root (this places RPP at `~/ros2_ws/src/robotics-performance-primitives`):

```bash
git lfs install
git clone --filter=blob:none --sparse \
    https://github.com/open-edge-platform/robotics-ai-suite.git ~/ros2_ws
cd ~/ros2_ws
git sparse-checkout set src/robotics-performance-primitives
```

To use the dedicated workspace path expected by `scripts/rpp_host_demo.py`, clone into `~/rpp-ws`
instead of `~/ros2_ws` so RPP lives at `~/rpp-ws/src/robotics-performance-primitives`.

<details>
<summary>Sparse checkout for a single component</summary>

If you need only one component, narrow the sparse checkout to that component:

```bash
git lfs install
git clone --filter=blob:none --sparse \
    https://github.com/open-edge-platform/robotics-ai-suite.git ~/ros2_ws
cd ~/ros2_ws
git sparse-checkout set src/robotics-performance-primitives/rpp/<domain>/<component>
```

</details>

## 2. Automated install (recommended)

Run [rpp_host_install.sh](../../scripts/rpp_host_install.sh) from the cloned repository as a normal
user (never as `root`):

```bash
cd ~/ros2_ws/src/robotics-performance-primitives

# Build the full RPP stack.
./scripts/rpp_host_install.sh

# Build only selected packages and their dependencies.
./scripts/rpp_host_install.sh --packages-up-to policy_execution_guardrails
```

Pass `--packages-up-to <pkg>...` to build only selected packages.
Pass `--with-mujoco` and `--with-sapien` if you plan to run the simulator natively on the host.

<details>
<summary>What rpp_host_install.sh does and all options</summary>

Available options for `rpp_host_install.sh`:

| Option                      | Default | Effect                                                                    |
| --------------------------- | ------- | ------------------------------------------------------------------------- |
| `--packages-up-to <pkg>...` | All     | Build only the listed packages and their dependencies                     |
| `--with-mujoco`             | Off     | Install MuJoCo 4 Python bindings (`mujoco-core`, `pycollada`)             |
| `--with-sapien`             | Off     | Install the SAPIEN 3 Vulkan renderer (`sapien==3.0.3`) and ANV layer      |

The installer performs five steps:

1. Verifies Ubuntu 24.04, `/opt/ros/jazzy/setup.bash`, workspace layout (`<ws>/src` or
   `<ws>/src/<repo-name>`), and required CLI tools.
2. Raises `net.core.rmem_max` and `net.core.rmem_default` to 4 MB in
   `/etc/sysctl.d/90-rpp-dds.conf` so DDS does not drop camera frames.
3. Pulls Git LFS assets, imports the pinned third-party repositories into `rpp/third_party/`, and
   ignores `franka-ros2/realtime_tools` so it does not shadow the ROS 2 distribution package.
4. Creates `<ws>/.venv` (`--system-site-packages`) with NumPy 1.x ABI constraints and installs
   Python requirements.
5. Runs `rosdep install`, configures `libfranka` support when present, and runs a `Release`
   `colcon build` from `<ws>`.

</details>

## 3. Manual install (vcs, rosdep, colcon)

Run the ROS tools directly if you want to use an existing Python environment or build a single
package manually:

```bash
cd ~/ros2_ws/src/robotics-performance-primitives
python3 -m deployment.render.repo_manifests | vcs import rpp
touch rpp/third_party/franka-ros2/realtime_tools/COLCON_IGNORE

source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
rosdep install --from-paths src/robotics-performance-primitives --ignore-src -y \
    --rosdistro jazzy -r \
    --skip-keys "fastcdr rti-connext-dds-6.0.1 urdfdom_headers libfranka libgl-dev"
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Always build with `-DCMAKE_BUILD_TYPE=Release`.
Unoptimized builds make the real-time controllers and perception pipelines miss their timing
budgets.

<details>
<summary>Overlay workspaces and unresolved rosdep keys</summary>

`colcon` discovers packages at any depth under `src/`, so existing workspace packages keep building
alongside RPP.
To keep RPP separate from an existing install, build it as an overlay workspace:

1. Source your existing underlay: `source ~/my_ws/install/setup.bash`.
2. Create a separate workspace with a partial clone into `~/rpp-ws` (`src/robotics-performance-primitives`) and build from `~/rpp-ws`.
3. Source `~/rpp-ws/install/setup.bash` after the underlay.

With the `--skip-keys` list above, `rosdep` succeeds and reports these unresolved keys:

| Key                                       | Needed by                                                                                    | Action                                                                                                                               |
| ----------------------------------------- | -------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------ |
| `libfranka`                               | `franka_hardware`, `franka_continuous_gripper`, `franka_gripper`, `franka_semantic_components` | Install the Franka SDK ([libfranka recipe](../../scripts/recipes/libfranka.docker.sh)), or skip those packages with `--packages-skip` |
| `ament_python`                            | Python packages                                                                              | Build type declared in `package.xml`, not an APT package; safe to ignore                                                             |
| `libassimp-dev`, `libqhull-dev`, `opencv` | `policy_execution_guardrails`, `semantic_vision_core`, `semantic_vision_ros`                 | Install the system libraries with `apt`                                                                                              |
| `python3-pybullet`                        | `physics_sim_pybullet`                                                                       | Install `pybullet` with `pip` (`rpp_host_install.sh` handles this)                                                                   |

If `libfranka` is not installed, skip the Franka hardware packages during the build:

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
    --packages-skip franka_continuous_gripper franka_hardware franka_gripper franka_semantic_components
```

</details>

## 4. Use the workspace

Source the workspace in each new shell:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/.venv/bin/activate
source ~/ros2_ws/install/setup.bash
```

## 5. Package directory

Use `colcon build --packages-up-to <package>` or
`./scripts/rpp_host_install.sh --packages-up-to <package>` to build only the packages you need and
their dependencies.
See the [component catalog](workspace-layout.md#component-catalog) for the complete list of
first-party packages, standalone C++ libraries, and package documentation, and
[external third-party manifest](workspace-layout.md#external-third-party-manifest) for imported
upstream packages.

## 6. Run the simulated demo natively

On Ubuntu 24.04 with ROS 2 Jazzy, you can run the simulated demo stages directly as host processes
in `tmux` without Docker containers.

1. Prepare `~/rpp-ws/site` with `rendered/runtime.json`, `bundle/config`, and `models/semantic`.
2. Verify that `~/rpp-ws/rpp-dds.env` exports `ROS_DOMAIN_ID`,
   `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, and `CYCLONEDDS_URI`.
3. Start the demo with the host runner:

   ```bash
   python3 ~/rpp-ws/src/robotics-performance-primitives/scripts/rpp_host_demo.py up \
       --site ~/rpp-ws/site --workspace ~/rpp-ws
   ```

Check status or stop all native stages with the same script:

```bash
python3 ~/rpp-ws/src/robotics-performance-primitives/scripts/rpp_host_demo.py status
python3 ~/rpp-ws/src/robotics-performance-primitives/scripts/rpp_host_demo.py down
```

Attach to the running session with `tmux attach -t rpp-sim`.
Pass `--no-ui` to skip the operator panel, and pass `--no-verify` to skip readiness checks.

<details>
<summary>Native tmux layout and startup details</summary>

Each stage runs in a named `tmux` pane grouped across three windows:

| Window       | Panes                                                                                                                    |
| ------------ | ------------------------------------------------------------------------------------------------------------------------ |
| `control`    | `sim`, `robot-hardware`, `controllers`, `constrained-control` (`env-colliders` and `constraint-control`), `action-chunk` |
| `perception` | `online-calibration`, `tsdf`, `semantic`                                                                                 |
| `management` | `mode-manager`, `orchestrator`, `operator-ui`, `vla-tui`                                                                 |

The `up` command maps `rendered/runtime.json`, `bundle/`, and `models/semantic` from the site into
a host layout under `~/rpp-ws/host`.
Unless you pass `--sim-host`, it starts the local simulator first.
It then starts `robot-hardware` (`sim_control.launch.py`) locally so `ros2_control` runs on the
control host, verifies that the hardware interfaces and arm controller are active, and starts the
remaining panes until ESDF, semantic tracks, and the coordinator report ready.

Each pane writes logs to `~/rpp-ws/host/logs`.
The `controllers` pane monitors controllers without modifying them.
The `vla-tui` pane runs `fr3_vla` from `~/models/lerobot_pi05_droid_openvino` with `dry_run`
enabled.

</details>

For splitting the simulator onto a second workstation, see the
[dual-machine simulated demo](../testing/dual-machine-demo.md).

## 7. Keep the workspace current

Pull the monorepo and update the imported third-party repositories:

```bash
git -C ~/ros2_ws/src/robotics-performance-primitives pull
cd ~/ros2_ws/src/robotics-performance-primitives/rpp && vcs pull .
```

## Related guides

Use these guides for container workflows, host accelerator drivers, and standalone control launches:

- [Dev container](devcontainer.md). Run the same workspace inside a VS Code dev container.
- [Host accelerators](host-accelerators.md). Install host-native OpenVINO, Intel GPU, and Intel NPU
  drivers.
- [Workspace layout and component catalog](workspace-layout.md). Browse the repository layout,
  component list, and third-party manifest.
- [Simulated demo](../testing/simulated-demo.md) and
  [real-hardware deployment guide](../deployment/README.md). Run the containerized deployment stack.
