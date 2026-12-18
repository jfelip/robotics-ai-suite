# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

FROM ros:jazzy-ros-base-noble@sha256:103b6c417973394659af6804d4917cd489b91e5ed22eb7bef263025a3bed2410 AS runtime-base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-controller-manager-msgs \
    ros-jazzy-tf2-geometry-msgs ros-jazzy-interactive-markers ros-jazzy-control-msgs \
    python3-numpy python3-yaml python3-opencv libyaml-cpp0.8 \
    && find /var/lib/apt/lists -type f -delete
COPY operate/runtime.py /opt/rpp-deploy/runtime.py
COPY images/runtime-entrypoint.sh /opt/rpp-deploy/entrypoint.sh
RUN chmod 755 /opt/rpp-deploy/entrypoint.sh
ENV PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR=/tmp/ros
ENTRYPOINT ["/opt/rpp-deploy/entrypoint.sh"]

FROM runtime-base AS build-tools
ENV CMAKE_BUILD_PARALLEL_LEVEL=2
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential python3-colcon-common-extensions libopencv-dev libeigen3-dev libyaml-cpp-dev \
    ros-jazzy-apriltag \
    ros-jazzy-rosidl-default-generators ros-jazzy-ament-cmake-python ros-jazzy-xacro \
    && find /var/lib/apt/lists -type f -delete
WORKDIR /build

FROM build-tools AS builder
COPY --from=perception semantic_vision_msgs /build/src/semantic_vision_msgs/
COPY --from=robot franka_continuous_gripper_msgs /build/src/franka_continuous_gripper_msgs/
COPY --from=executor action_chunk_executor /build/src/action_chunk_executor/
COPY --from=manipulation object-manipulation-primitives /build/src/object_manipulation_primitives/
RUN source /opt/ros/jazzy/setup.bash && colcon build --merge-install \
    --install-base /opt/rpp --executor sequential \
    --packages-select semantic_vision_msgs franka_continuous_gripper_msgs \
      action_chunk_executor object_manipulation_primitives \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

FROM runtime-base AS orchestration
COPY --from=builder /opt/rpp /opt/rpp
USER 1000:1000
WORKDIR /tmp

FROM build-tools AS calibration-builder
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-image-transport \
    && find /var/lib/apt/lists -type f -delete
COPY --from=camera_shm rpp_camera_msgs /build/src/rpp_camera_msgs/
COPY --from=camera_shm rpp_camera_shm /build/src/rpp_camera_shm/
COPY --from=online_calibration . /build/src/online_camera_calibration/
RUN source /opt/ros/jazzy/setup.bash && colcon build --merge-install \
    --install-base /opt/rpp --executor sequential \
    --packages-select rpp_camera_msgs rpp_camera_shm online_camera_calibration \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

FROM runtime-base AS calibration
# image_transport and its compressed plugin: the calibration reads the colour as raw or compressed.
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-apriltag \
    ros-jazzy-image-transport ros-jazzy-compressed-image-transport \
    && find /var/lib/apt/lists -type f -delete
COPY --from=calibration-builder /opt/rpp /opt/rpp
USER 1000:1000
WORKDIR /tmp

FROM builder AS ui-builder
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-rviz2 ros-jazzy-realsense2-description qtbase5-dev && find /var/lib/apt/lists -type f -delete
COPY --from=manipulation object-manipulation-primitives-rviz /build/src/object_manipulation_primitives_rviz/
COPY --from=robot panda_umi_description /build/src/panda_umi_description/
COPY --from=robot panda_umi_demo.rviz /build/src/panda_umi_demo.rviz
COPY --from=franka_description . /build/src/franka_description/
RUN source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && \
    colcon build --merge-install --install-base /opt/rpp --executor sequential \
    --packages-select object_manipulation_primitives_rviz \
      panda_umi_description franka_description \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

FROM runtime-base AS ui
# RViz's Qt xcb platform plugin needs these shared libraries on a desktop display; the
# D405 model needs the RealSense description. The compressed image plugin shows the camera
# panels, which subscribe to the compressed streams.
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-rviz2 ros-jazzy-realsense2-description ros-jazzy-image-transport-plugins \
    libxcursor1 libxkbcommon-x11-0 libxcb-cursor0 libxcb-icccm4 \
    libxcb-image0 libxcb-keysyms1 libxcb-render-util0 libxcb-xinerama0 libxcb-xkb1 \
    && find /var/lib/apt/lists -type f -delete
COPY --from=ui-builder /opt/rpp /opt/rpp
USER 1000:1000
WORKDIR /tmp
