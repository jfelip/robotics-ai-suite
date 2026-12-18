# shellcheck shell=bash
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
# Sourced from ~/.bashrc in the dev container: ROS 2, the RPP packages, the colcon overlay and the
# workspace helpers. RPP_WORKSPACE is the mounted repository (the devcontainer sets it).
source /opt/ros/jazzy/setup.bash
source /opt/rpp/setup.bash 2>/dev/null
if [ -f "$HOME/rpp-ws/install/setup.bash" ]; then
    source "$HOME/rpp-ws/install/setup.bash"
fi
export RPP_WORKSPACE="${RPP_WORKSPACE:-$HOME/rpp-ws/src}"

# rosdep keys this image already satisfies or intentionally skips:
# - libfranka is in /opt/franka; librealsense2 and libqhull-dev are pre-installed via apt.
# - ament_python is a build type, python3-pybullet is installed via pip, numpy is python3-numpy,
#   and mock_components is provided by ros-jazzy-ros2-control.
# - ros_gz_bridge is only used by the optional Gazebo simulation backend (RPP uses MuJoCo/PyBullet).
RPP_ROSDEP_SKIP_KEYS="libfranka librealsense2 libqhull-dev ament_python python3-pybullet numpy mock_components ros_gz_bridge fastcdr rti-connext-dds-6.0.1 urdfdom_headers libgl-dev"

# Resolve the ROS dependencies of the workspace. Run once, and again after a package.xml changes.
rpp-deps() {
    # Ensure unused sub-packages in multi-package third-party checkouts (e.g. franka-ros2's
    # Gazebo/Robotiq/ZED/mobile packages) are ignored before rosdep scans the workspace.
    (cd "$RPP_WORKSPACE" && python3 -m deployment.render.repo_manifests --ignore-unused >/dev/null 2>&1 || true)
    rosdep install --from-paths "$RPP_WORKSPACE" --ignore-src -r -y --rosdistro jazzy --skip-keys "$RPP_ROSDEP_SKIP_KEYS" "$@"
}

# Build the workspace into ~/rpp-ws/{build,install,log}. Extra arguments go to colcon.
rpp-build() {
    local cmake_args=(-DCMAKE_BUILD_TYPE=Release)
    # The OpenVINO venv and libfranka are not on the default CMake search path; the perception and
    # control builders pass the same directories.
    local openvino_dir=/opt/openvino/lib/python3.12/site-packages/openvino/cmake
    [ -d "$openvino_dir" ] && cmake_args+=("-DOpenVINO_DIR=$openvino_dir")
    [ -d /opt/franka/lib/cmake/Franka ] && cmake_args+=(-DFranka_DIR=/opt/franka/lib/cmake/Franka)
    local status=0
    (cd "$RPP_WORKSPACE" && colcon --log-base "$HOME/rpp-ws/log" build --base-paths . \
        --build-base "$HOME/rpp-ws/build" --install-base "$HOME/rpp-ws/install" \
        --cmake-args "${cmake_args[@]}" "$@") || status=$?
    # Load the new overlay in this terminal, so rpp-services sees the built packages.
    if [ -f "$HOME/rpp-ws/install/setup.bash" ]; then source "$HOME/rpp-ws/install/setup.bash"; fi
    return $status
}

# Empty the build, install and log trees. They are named volumes, so the directories stay.
rpp-clean() {
    find "$HOME/rpp-ws/build" "$HOME/rpp-ws/install" "$HOME/rpp-ws/log" -mindepth 1 -delete
}

# Start and stop the services of a site rendered inside the container. RPP_SITE picks the site
# (default sim-manipulation). Render it first:
#   python3 -m deployment.render.compose --config sites/<site>/site.yaml --output sites/<site>/rendered --profile full
rpp-services() {
    local site="${RPP_SITE:-sim-manipulation}"
    (cd "$RPP_WORKSPACE" && python3 -m deployment.operate.dev_services \
        --compose "sites/${site}/rendered/compose.yaml" "$@")
}
