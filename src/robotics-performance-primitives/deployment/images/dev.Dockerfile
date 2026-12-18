# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
#
# Developer image for the VS Code dev container. It is the `dev` family in runtime.sources.yaml:
# the perception runtime (OpenVINO, GPU, RealSense, camera and perception packages) plus the
# libfranka install from the control runtime, plus the tools a developer uses to build and edit
# the workspace. The workspace itself is bind-mounted; colcon builds it on top of /opt/rpp.
# Build with deployment/build/build_runtime.py --family dev, or let VS Code build it from
# deployment/render/devcontainer.py. Both use this file and the same build arguments.

ARG RPP_BASE_IMAGE=rpp-perception:0.1.0
ARG RPP_FRANKA_IMAGE=rpp-control:0.1.0
FROM ${RPP_FRANKA_IMAGE} AS franka
FROM ${RPP_BASE_IMAGE} AS dev

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
USER root
ARG USERNAME=rpp_dev
ARG USER_UID=1000
ARG HTTP_PROXY=""
ARG HTTPS_PROXY=""
ARG NO_PROXY=""
ENV DEBIAN_FRONTEND=noninteractive \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_CONSTRAINT=/etc/rpp/pip-constraints.txt

# apt does not read the proxy variables, and the Intel repositories (oneAPI, RealSense) are needed.
# IPv4 is forced because the IPv6 path fails on some networks. The proxy file is removed below, so the
# image keeps no site-specific proxy; the dev container writes its own from its environment.
RUN printf 'Acquire::ForceIPv4 "true";\n' > /etc/apt/apt.conf.d/99rpp-network \
 && if [ -n "$HTTP_PROXY" ] || [ -n "$HTTPS_PROXY" ]; then \
      printf 'Acquire::http::Proxy "%s";\nAcquire::https::Proxy "%s";\n' "$HTTP_PROXY" "$HTTPS_PROXY" \
        > /etc/apt/apt.conf.d/99rpp-build-proxy; \
    fi

# libfranka and its runtime libraries; the control image builds it at /opt/franka.
COPY --from=franka /opt/franka /opt/franka
RUN echo /opt/franka/lib > /etc/ld.so.conf.d/franka.conf && ldconfig

COPY images/dev-pip-constraints.txt /etc/rpp/pip-constraints.txt

RUN apt-get update && apt-get install -y --no-install-recommends \
    sudo ca-certificates curl wget gnupg ros-dev-tools ros-jazzy-ament-cmake-clang-format \
    ros-jazzy-pinocchio \
    git git-lfs ffmpeg vim tmux terminator ssh bat zsh fonts-powerline tree net-tools iperf \
    usbutils pciutils dbus-x11 build-essential cmake python3-venv python3-pip python3-tk \
    libosmesa6-dev libpoco-dev libeigen3-dev \
    python3-pytest-cov python3-pytest-repeat python3-pytest-rerunfailures \
    python3-flake8-docstrings python3-flake8-blind-except python3-flake8-builtins \
    python3-flake8-comprehensions python3-flake8-import-order python3-flake8-quotes

# Simulator runtime and builder packages, the same set as the control image (deployment/images/control.Dockerfile):
# ros2_control and controllers, MoveIt core, Ruckig, the RealSense description, and the Eigen
# build tools. The simulator's controllers and move_group load them, and rosdep does not declare them.
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher ros-jazzy-realsense2-description ros-jazzy-xacro \
    ros-jazzy-ruckig ros-jazzy-moveit-core libpoco-dev libfmt-dev libfcl-dev \
    ros-jazzy-eigen3-cmake-module ros-jazzy-rosidl-default-generators

# Build tools and libraries for the workspace packages: the oneAPI compiler (matching the
# perception builder for Intel GPU tooling), RealSense, OpenCV and the libraries that
# rosdep does not resolve here (see docs/development/ros-workspace.md, section 4).
RUN apt-get update && apt-get install -y --no-install-recommends \
    intel-oneapi-compiler-dpcpp-cpp-2026.1=2026.1.1-325 \
    librealsense2-dev libv4l-dev libopencv-dev libyaml-cpp-dev libassimp-dev libqhull-dev

# oneVPL, Level Zero and VA development packages from the kobuk-team/intel-graphics PPA
# configured in the perception base image.
RUN apt-get update && apt-get install -y --no-install-recommends \
    libvpl-dev libze-dev libva-dev

# The apt lists stay in this image so that `rosdep install` can resolve apt keys without a first
# `apt-get update`; run `sudo apt-get update` to refresh them.
# Docker CLI and the compose plugin: the demo is rendered and started from inside the container
# when the site enables development.docker_socket. Without the socket the CLI cannot reach a daemon.
RUN apt-get update && apt-get install -y --no-install-recommends docker.io docker-compose-v2

# Pyrender pins PyOpenGL 3.1.0 in its metadata, but works with newer versions.
RUN python3 -m pip install --no-cache-dir --no-deps 'pyrender>=0.1.45' \
 && python3 -m pip install --no-cache-dir 'PyOpenGL>=3.1.7' 'networkx>=3.0' \
    freetype-py imageio 'matplotlib>=3.9' Pillow 'transforms3d>=0.4.2' \
    'pyglet>=1.4.10' scipy six trimesh

# PyBullet and MuJoCo 4 for physics_sim_pybullet and physics_sim_mujoco; rosdep cannot resolve them on noble.
RUN python3 -m pip install --no-cache-dir 'pybullet==3.2.7' 'mujoco-core==4.0.1' 'pycollada==0.9.3' transforms3d

# Deployment tooling (render, preflight and bring-up run inside the container).
COPY requirements.txt /etc/rpp/requirements.txt
RUN python3 -m pip install --no-cache-dir --ignore-installed -r /etc/rpp/requirements.txt

# The OpenVINO venv under /opt/openvino is added after the system packages, so the system NumPy
# stays first for the ROS binaries.
RUN echo /opt/openvino/lib/python3.12/site-packages > /usr/lib/python3/dist-packages/rpp-openvino.pth

# The ROS base image has an 'ubuntu' user at UID 1000; remove it so the host UID can be used.
RUN if id ubuntu >/dev/null 2>&1; then userdel -r ubuntu; fi \
 && for group in video render kvm; do getent group "$group" >/dev/null || groupadd "$group"; done \
 && useradd --create-home --shell /bin/bash --uid "$USER_UID" --user-group -G sudo,video,render,kvm "$USERNAME" \
 && echo '%sudo ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/rpp-dev \
 && chmod 0440 /etc/sudoers.d/rpp-dev

RUN rm -f /etc/apt/apt.conf.d/99rpp-build-proxy

USER ${USERNAME}
WORKDIR /home/${USERNAME}
ENV NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=compute,graphics,utility,display
# rosdep needs the user's cache before `rosdep install` works; the colcon workspace directories are
# created here so that named volumes for build/install/log take the user's ownership.
RUN rosdep update \
 && mkdir -p "$HOME/rpp-ws/build" "$HOME/rpp-ws/install" "$HOME/rpp-ws/log"
COPY images/dev-shell.sh /etc/rpp/dev-shell.sh
RUN echo '. /etc/rpp/dev-shell.sh' >> ~/.bashrc
ENTRYPOINT ["terminator", "-u"]
