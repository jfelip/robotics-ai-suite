# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

ARG RPP_BASE_IMAGE=rpp-perception:0.1.0
FROM ${RPP_BASE_IMAGE} AS base
USER root
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    libgomp1 libturbojpeg ros-jazzy-controller-manager \
    && find /var/lib/apt/lists -type f -delete

FROM base AS ros-builder
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential python3-colcon-common-extensions ros-jazzy-rosidl-default-generators \
    && find /var/lib/apt/lists -type f -delete
COPY --from=franka_ros franka_msgs /build/src/franka_msgs/
COPY --from=robot franka_continuous_gripper_msgs /build/src/franka_continuous_gripper_msgs/
COPY --from=vla_runtime src/fr3_vla /build/src/fr3_vla/
WORKDIR /build
RUN source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && \
    colcon build --base-paths /build/src --merge-install --install-base /opt/rpp \
    --packages-select franka_msgs franka_continuous_gripper_msgs fr3_vla \
    --executor sequential --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

FROM base AS python-builder
COPY --from=vla_runtime requirements-pi05.lock /tmp/requirements-pi05.lock
RUN python3 -m venv --system-site-packages /opt/pi05 && \
    /opt/pi05/bin/python -m pip install --require-hashes --no-cache-dir \
    --retries 0 --timeout 30 --disable-pip-version-check -r /tmp/requirements-pi05.lock && \
    /opt/pi05/bin/python -m pip check

FROM base AS runtime
COPY --from=python-builder /opt/pi05 /opt/pi05
COPY --from=ros-builder /opt/rpp /opt/rpp
COPY --from=vla_runtime requirements-pi05.lock /opt/rpp/requirements-pi05.lock
COPY images/pi05-entrypoint.sh /usr/local/bin/pi05-entrypoint
RUN chmod 755 /usr/local/bin/pi05-entrypoint && mkdir -p /opt/rpp/home && \
    HOME=/opt/rpp/home /opt/pi05/bin/python -c \
    'from openvino_telemetry.utils.opt_in_checker import OptInChecker, ConsentCheckResult; assert OptInChecker().update_result(ConsentCheckResult.DECLINED)'
ENV PYTHONNOUSERSITE=1 HOME=/opt/rpp/home ROS_HOME=/tmp/ros ROS_LOG_DIR=/tmp/ros
USER 1000:1000
WORKDIR /tmp
