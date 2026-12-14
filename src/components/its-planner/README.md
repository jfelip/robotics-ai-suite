<!--
Copyright (C) 2025 Intel Corporation

SPDX-License-Identifier: Apache-2.0
-->

# ITS Planner (Intelligent Sampling and Two-Way Search Path Planner)

## Documentation

Comprehensive documentation on this component is available here: [dev guide](https://developer.robotics.intel.com/development-stack/components/navigation/its-path-planner-plugin/).

## Overview

The ITS Planner is a global path planner module for ROS2 Navigation based on Intelligent Sampling and Two-Way
Search (ITS). This plugin is designed for efficient path planning using either Probabilistic Road Map (PRM) or
Deterministic Road Map (DRM) approaches.

The ITS planner takes a global 2D costmap (`nav2_costmap_2d::Costmap2D`) and start and goal poses
(`geometry_msgs::msg::PoseStamped`) as input. It outputs 2D path waypoints. The planner converts the costmap
into a roadmap, which can be saved to a text file and reused for multiple queries. Once a roadmap is generated,
ITS conducts a two-way search to find a path from the source to the destination. A smoothing filter or Catmull
spline interpolation can be used to create a smooth, continuous path. The resulting path uses the ROS navigation
message type (`nav_msgs::msg`).

The ITS plugin does not support continuous replanning. Use a simple behavior tree with ComputePathToPose and
FollowPath nodes.

## Get Started

### System Requirements

Prepare the target system following the [official documentation](https://developer.robotics.intel.com/development-stack/platform_foundation/getting_started/).

### Build

The build, test, and packaging targets come in two flavors:

- **Containerized targets** (`container-*`) run everything inside a ROS 2 Docker container on the host, so no local ROS installation is required. These are recommended for most users and for CI.
- **Native targets** (`build`, `test`, `package`) run directly and assume an already prepared ROS 2 environment (for example, inside the container or on a configured host).

Set `ROS_DISTRO` to one of the supported ROS 2 distributions (`humble` or `jazzy`).

#### Build and test in a container

```bash
ROS_DISTRO=humble make container-test
# or
ROS_DISTRO=jazzy make container-test
```

This builds the patched upstream `nav2-msgs`/`nav2-amcl` packages, installs the per-package Debian build dependencies, and then builds and tests all ROS packages with colcon:

- `ros-${ROS_DISTRO}-its-planner`
- `ros-${ROS_DISTRO}-its-relocalization`
- `ros-${ROS_DISTRO}-its-send-localization`
- `ros-${ROS_DISTRO}-nav2-bringup-collab`

#### Build Debian packages in a container

```bash
ROS_DISTRO=humble make container-package
# or
ROS_DISTRO=jazzy make container-package
```

This produces native Debian packages with CPack (package versions are sourced from the per-distro changelog files). Generated `.deb` files are written to `build/debian-packages/packages/`.

#### Native targets

If you already have a matching ROS 2 environment sourced, you can run the native targets directly:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash   # ROS_DISTRO=humble or jazzy
make build     # colcon build only
make test      # colcon build and test
make package   # CPack Debian packages
```

To clean all build artifacts:

```bash
make clean
```

### Install

If Ubuntu 22.04 with Humble or Ubuntu 24.04 with Jazzy is used, source the matching ROS setup:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash   # ROS_DISTRO=humble or jazzy
```

Install the ``ros-${ROS_DISTRO}-its-planner`` Debian package from the Intel Robotics AI Suite APT repo:

```bash
sudo apt install ros-${ROS_DISTRO}-its-planner
```

Or install locally packaged Debian artifacts:

```bash
sudo apt update
sudo apt install ./build/debian-packages/packages/ros-${ROS_DISTRO}-its-planner_*_amd64.deb
```

### Development

There is a set of prepared Makefile targets to speed up the development.

The repository follows the migrated packaging layout where package components are addressed via `src/` entries declared in `robotics-project.json`.
This metadata is consumed by CI and local Makefile targets for build, test, and package operations.

In particular, use the following Makefile target to run code linters:

```bash
make lint
```

To run license compliance validation:

```bash
make license-check
```

To see a full list of available Makefile targets:

```bash
make help
```

```text
Target                       Description
------                       -----------
build                        Build selected ROS packages with Colcon for local development
build-nav2-amcl              Build patched ros-<distro>-nav2-amcl .deb from upstream source
build-nav2-msgs              Build patched ros-<distro>-nav2-msgs .deb from upstream source
clean                        Remove local build, install, log, and package artifacts
container-debian-build-deps  Generate Debian Build-Depends in container
container-package            Build Debian packages inside ROS container on host
container-test               Build & test with Colcon inside ROS container on host
debian-build-deps            Generate Debian Build-Depends control files without configuring components
help                         Display this help message
install-debian-build-deps    Install generated Debian Build-Depends with APT
install-patched-nav2         Install locally built patched nav2 msgs/amcl .deb files (overlays stock nav2)
license-check                Perform a REUSE license check using docker container https://hub.docker.com/r/fsfe/reuse
lint                         Run all sub-linters using super-linter (using linters defined for this repo only)
lint-all                     Run super-linter over entire repository (auto-detects code to lint)
package                      Build Debian packages natively using CPack
source-package               Create source package tarball
test                         Build & test selected ROS packages with Colcon
```

## Usage

### Configuration Parameters

To use this plugin, add the following parameters to the distro-specific nav2 params file (e.g., `nav2_params_${ROS_DISTRO}.yaml`):

```yaml
planner_server:
  ros__parameters:
    expected_planner_frequency: 0.01
    use_sim_time: True
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "its_planner::ITSPlanner"
      interpolation_resolution: 0.05
      catmull_spline: False
      smoothing_window: 15
      buffer_size: 10
      build_road_map_once: True
      min_samples: 250
      roadmap: "PROBABILISTIC"
      w: 32
      h: 32
      n: 2
```

**Parameter Descriptions:**

- `catmull_spline`: If true, interpolate the ITS path using a Catmull spline; otherwise, use a smoothing filter.
- `smoothing_window`: The smoothing filter's window size, measured in grid cells.
- `buffer_size`: The minimum distance, in grid cells, between roadmap samples and obstacles.
- `build_road_map_once`: If true, load the roadmap from the saved file; otherwise, generate a new roadmap.
- `min_samples`: The minimum number of samples required to generate the roadmap.
- `roadmap`: Either `PROBABILISTIC` or `DETERMINISTIC`.
- `w`: The width of the window used for intelligent sampling.
- `h`: The height of the window used for intelligent sampling.
- `n`: The minimum number of samples required in an area defined by `w` and `h`.

### Running ITS Planner

Run the following script to set environment variables (select your distro):

```bash
source /opt/ros/$ROS_DISTRO/setup.bash        # ROS_DISTRO=humble or jazzy
export TURTLEBOT3_MODEL=waffle

# Set Gazebo model path (variable name differs between distributions)
if [ "$ROS_DISTRO" = "jazzy" ]; then
    export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:/opt/ros/$ROS_DISTRO/share/turtlebot3_gazebo/models
else
    export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:/opt/ros/$ROS_DISTRO/share/turtlebot3_gazebo/models
fi
```

To launch the default ITS planner for a differential-drive robot, run:

```bash
ros2 launch its_planner its_differential_launch.py use_sim_time:=true
```

ITS Planner also supports Ackermann steering. To launch the Ackermann ITS planner, run:

```bash
ros2 launch its_planner its_ackermann_launch.py use_sim_time:=true
```

### Navigation Usage

After launching ROS 2 Navigation and the ITS planner plugin, locate the robot in the Gazebo world and find the
same position in the RViz display.

1. In RViz, set the initial pose by clicking the "2D Pose Estimate" button.
2. Click the map at the robot's position.
3. Click the "Navigation2 Goal" button and choose a goal position.

The planner generates a path, and the robot follows it toward the goal.

For detailed instructions, follow the ROS 2 Navigation usage guide: [Navigation usage](https://docs.nav2.org/getting_started/index.html#navigating)

### Ackermann Steering Support

This plugin also supports a global path planner based on ITS for Ackermann steering vehicles, which maneuver with car-like controls and a limited turning radius. This version of the planner is based on the concept of [Dubins Paths](https://en.wikipedia.org/wiki/Dubins_path), and uses an adapted version of [AndrewWalker's Dubins Curves implementation](https://github.com/AndrewWalker/Dubins-Curves).

The Ackermann steering version of this plugin uses additional parameters in `nav2_params_dubins_${ROS_DISTRO}.yaml`:

<!-- markdownlint-disable MD033 -->
<pre><code>planner_server:
  ros__parameters:
    expected_planner_frequency: 0.01
    use_sim_time: True
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "its_planner::ITSPlanner"
      interpolation_resolution: 0.05
      catmull_spline: False
      smoothing_window: 15
      buffer_size: 10
      build_road_map_once: True
      min_samples: 250
      roadmap: "PROBABILISTIC"
      w: 32
      h: 32
      n: 2
    <b>-- Dubins Specific --
      dubins_path: True
      turn_radius: .22
      robot_radius: .25
      yaw_tolerance: .125
      use_final_heading: True</b>
</code></pre>

**Dubins-Specific Parameters:**

- `dubins_path`: If true, the ITS algorithm will utilize Dubins Paths to form a global path that can be followed by an Ackermann steering vehicle.
- `turn_radius`: The minimum turning radius of the robot, in world scale.
- `robot_radius`: The radius of the robot, in world scale.
- `yaw_tolerance`: The amount (+/-) by which the heading angles of the end positions of the intermediate Dubins curves may vary, in radians. Does not apply to the final Goal heading.
- `use_final_heading`: Whether to use the goal heading specified by the `geometry_msgs::msg::PoseStamped` message or not.

## Try It in a Canonical Workshop

[workshop/](workshop/README.md) runs this component in a [Canonical Workshop](https://ubuntu.com/workshop/docs/) container (`its-planner` on Jazzy, `its-planner-humble` on Humble) with the host's Intel GPU and NPU passed through, installed with the Robotics AI Suite installer. See [Canonical Workshop environments](../../workshops/README.md) for the prerequisites and the other workshops.

## License

``its-planner`` is licensed under [Apache 2.0 License](./LICENSES/Apache-2.0.txt).
