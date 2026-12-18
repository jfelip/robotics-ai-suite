# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

FROM ros:jazzy-ros-base-noble@sha256:103b6c417973394659af6804d4917cd489b91e5ed22eb7bef263025a3bed2410 AS runtime-base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
    ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-realsense2-description \
    ros-jazzy-xacro ros-jazzy-pinocchio ros-jazzy-ruckig ros-jazzy-moveit-core \
    libpoco-dev libfmt-dev libfcl-dev libassimp-dev python3-numpy python3-yaml \
    && find /var/lib/apt/lists -type f -delete
COPY operate/runtime.py /opt/rpp-deploy/runtime.py
COPY images/runtime-entrypoint.sh /opt/rpp-deploy/entrypoint.sh
RUN chmod 755 /opt/rpp-deploy/entrypoint.sh
ENV PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR=/tmp/ros
ENTRYPOINT ["/opt/rpp-deploy/entrypoint.sh"]

FROM runtime-base AS builder
ENV CMAKE_BUILD_PARALLEL_LEVEL=2
RUN apt-get update && apt-get install -y --no-install-recommends \
    git build-essential python3-colcon-common-extensions \
    ros-jazzy-eigen3-cmake-module ros-jazzy-rosidl-default-generators \
    && find /var/lib/apt/lists -type f -delete
RUN git clone --depth 1 --branch 0.20.4 --recurse-submodules --shallow-submodules \
    https://github.com/frankarobotics/libfranka.git /build/libfranka \
    && test "$(git -C /build/libfranka rev-parse HEAD)" = 95b406f47c97cedfbe426c04d8fb7f83a9885e1c \
    && source /opt/ros/jazzy/setup.bash \
    && cmake -S /build/libfranka -B /build/franka-build -DCMAKE_INSTALL_PREFIX=/opt/franka \
       -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF \
    && cmake --build /build/franka-build -j2 && cmake --install /build/franka-build
COPY --from=tsdf tsdf_esdf_cpu /build/tsdf/
RUN cmake -S /build/tsdf -B /build/tsdf-build -DCMAKE_INSTALL_PREFIX=/opt/rpp \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && cmake --build /build/tsdf-build -j2 --target tsdf_esdf_core tsdf_esdf_tsdf tsdf_esdf_esdf tsdf_esdf_surface tsdf_esdf_snapshot \
    && cmake --install /build/tsdf-build
COPY --from=robot . /build/src/robot/
COPY --from=franka_description . /build/src/franka_description/
COPY --from=franka_ros . /build/src/franka_ros/
COPY --from=control policy_execution_guardrails /build/src/policy_execution_guardrails/
COPY --from=control policy_execution_guardrails_msgs /build/src/policy_execution_guardrails_msgs/
COPY --from=generic_robot . /build/src/generic_robot_description/
COPY --from=cell . /build/src/pick_and_sort_cell/
COPY --from=tsdf tsdf_esdf_msgs /build/src/tsdf_esdf_msgs/
COPY --from=vla src/franka_fr3_arm_controllers /build/src/franka_fr3_arm_controllers/
WORKDIR /build
RUN apt-get update && apt-get install -y --no-install-recommends nlohmann-json3-dev \
    && find /var/lib/apt/lists -type f -delete
RUN source /opt/ros/jazzy/setup.bash && \
    colcon build --base-paths /build/src --merge-install --install-base /opt/rpp --executor sequential \
    --packages-select franka_description panda_umi_description \
      franka_msgs franka_hardware franka_semantic_components \
      franka_robot_state_broadcaster franka_fr3_arm_controllers franka_continuous_gripper_msgs \
      franka_continuous_gripper tsdf_esdf_msgs policy_execution_guardrails_msgs \
      policy_execution_guardrails generic_robot_description pick_and_sort_cell \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
      -DFranka_DIR=/opt/franka/lib/cmake/Franka -Dtsdf_esdf_cpu_DIR=/opt/rpp/lib/cmake/tsdf_esdf_cpu

FROM runtime-base AS control-runtime
ENV ROS_HOME=/tmp/ros
COPY --from=builder /opt/rpp /opt/rpp
COPY --from=builder /opt/franka /opt/franka
RUN echo /opt/franka/lib > /etc/ld.so.conf.d/franka.conf && ldconfig
USER 1000:1000
WORKDIR /tmp

# Simulated scene: replaces the robot driver and the cameras (compose hardware: simulated).
FROM runtime-base AS pybullet-wheel
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential python3-dev python3-pip \
    && find /var/lib/apt/lists -type f -delete
RUN python3 -m pip wheel --no-deps --no-binary pybullet --wheel-dir /wheels pybullet==3.2.7

FROM builder AS simulation-builder
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-image-transport ros-jazzy-pybind11-vendor python3-pybind11 \
    && find /var/lib/apt/lists -type f -delete
COPY --from=camera_shm rpp_camera_msgs /build/src/rpp_camera_msgs/
COPY --from=camera_shm rpp_camera_shm /build/src/rpp_camera_shm/
COPY --from=render_publisher rpp_render_publisher /build/src/rpp_render_publisher/
COPY --from=physics physics_sim_interfaces /build/src/physics_sim_interfaces/
COPY --from=physics physics_sim /build/src/physics_sim/
COPY --from=physics physics_sim_pybullet /build/src/physics_sim_pybullet/
COPY --from=physics physics_sim_mujoco /build/src/physics_sim_mujoco/
COPY --from=physics physics_sim_view /build/src/physics_sim_view/
COPY --from=environments rpp_env_core /build/src/rpp_env_core/
COPY --from=environments tabletop_manipulation /build/src/tabletop_manipulation/
COPY --from=environments rpp_pick_and_sort_environments /build/src/rpp_pick_and_sort_environments/
COPY --from=tf_utils . /build/src/tf_utils/
RUN source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && \
    colcon build --base-paths /build/src --merge-install --install-base /opt/rpp --executor sequential \
    --packages-select rpp_camera_msgs rpp_camera_shm rpp_render_publisher tf_utils \
      physics_sim_interfaces physics_sim physics_sim_view physics_sim_pybullet physics_sim_mujoco \
      rpp_env_core tabletop_manipulation rpp_pick_and_sort_environments \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
COPY images/vulkan-anv-compat/rpp_svulkan2_anv_compat.c /tmp/rpp_svulkan2_anv_compat.c
RUN mkdir -p /opt/rpp/lib \
    && gcc -shared -fPIC -O2 -Wall -Wextra -Werror \
       -o /opt/rpp/lib/libVkLayer_rpp_svulkan2_anv_compat.so \
       /tmp/rpp_svulkan2_anv_compat.c -lpthread \
    && rm -f /tmp/rpp_svulkan2_anv_compat.c

FROM runtime-base AS simulation-runtime
ENV ROS_HOME=/tmp/ros PYTHONUNBUFFERED=1
COPY images/simulation-requirements.txt /tmp/simulation-requirements.txt
COPY --from=pybullet-wheel /wheels /wheels
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip python3-opencv libegl1 libgl1 libgles2 libosmesa6 libglvnd0 \
    libvulkan1 mesa-vulkan-drivers \
    ros-jazzy-topic-tools ros-jazzy-tf2-ros ros-jazzy-image-transport ros-jazzy-cv-bridge \
    ros-jazzy-compressed-image-transport ros-jazzy-compressed-depth-image-transport \
    ros-jazzy-velocity-controllers ros-jazzy-position-controllers ros-jazzy-joint-trajectory-controller \
    ros-jazzy-forward-command-controller ros-jazzy-controller-manager \
    && python3 -m pip install --no-cache-dir --break-system-packages --no-deps pyrender==0.1.45 \
    && python3 -m pip install --no-cache-dir --break-system-packages --ignore-installed \
       --no-index --find-links /wheels pybullet==3.2.7 \
    && python3 -m pip install --no-cache-dir --break-system-packages --ignore-installed \
       -r /tmp/simulation-requirements.txt \
    && rm -rf /wheels /tmp/simulation-requirements.txt \
    && find /var/lib/apt/lists -type f -delete
COPY --from=simulation-builder /opt/rpp /opt/rpp
COPY --from=simulation-builder /opt/franka /opt/franka
COPY images/vulkan-anv-compat/VkLayer_rpp_svulkan2_anv_compat.json /usr/share/vulkan/implicit_layer.d/VkLayer_rpp_svulkan2_anv_compat.json
RUN echo /opt/franka/lib > /etc/ld.so.conf.d/franka.conf && ldconfig
# The robot description launch regenerates URDFs and converted meshes in the package shares.
RUN mkdir -p /opt/rpp/share/generic_robot_description/meshes \
    && chown -R 1000:1000 /opt/rpp/share/panda_umi_description/urdf /opt/rpp/share/generic_robot_description
ENV NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=graphics,utility,display
USER 1000:1000
WORKDIR /tmp
