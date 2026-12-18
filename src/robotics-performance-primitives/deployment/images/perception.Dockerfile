# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

FROM ros:jazzy-ros-base-noble@sha256:103b6c417973394659af6804d4917cd489b91e5ed22eb7bef263025a3bed2410 AS native-base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates curl gnupg \
    && curl -fsSL https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB \
       | gpg --dearmor -o /usr/share/keyrings/oneapi.gpg \
    && curl -fsSL https://librealsense.realsenseai.com/Debian/librealsenseai.asc \
       | gpg --dearmor -o /usr/share/keyrings/realsense.gpg \
    && curl -fsSL "https://keyserver.ubuntu.com/pks/lookup?op=get&search=0x0C0E6AF955CE463C03FC51574D098D70AFBE5E1F" \
       | gpg --dearmor -o /usr/share/keyrings/kobuk-intel-graphics.gpg \
    && gpg --show-keys --with-colons /usr/share/keyrings/kobuk-intel-graphics.gpg \
       | grep -q '^fpr:::::::::0C0E6AF955CE463C03FC51574D098D70AFBE5E1F:$' \
    && echo 'deb [signed-by=/usr/share/keyrings/oneapi.gpg] https://apt.repos.intel.com/oneapi all main' > /etc/apt/sources.list.d/oneapi.list \
    && echo 'deb [signed-by=/usr/share/keyrings/realsense.gpg] https://librealsense.realsenseai.com/Debian/apt-repo noble main' > /etc/apt/sources.list.d/realsense.list \
    && echo 'deb [signed-by=/usr/share/keyrings/kobuk-intel-graphics.gpg] https://ppa.launchpadcontent.net/kobuk-team/intel-graphics/ubuntu noble main' > /etc/apt/sources.list.d/kobuk-intel-graphics.list
# Intel GPU user-space packages (compute, Level Zero, media/VA-API, oneVPL) come from
# Intel's official Ubuntu 24.04 kobuk-team/intel-graphics PPA (no vendored .debs).
RUN apt-get update -o APT::Update::Error-Mode=any && apt-get install -y --no-install-recommends \
    intel-opencl-icd libze-intel-gpu1 libze1 \
    libigc2 libigdfcl2 libigdgmm12 \
    intel-media-va-driver-non-free libmfx-gen1.2 \
    libvpl2 libva2 libva-drm2 libva-x11-2 libva-wayland2 libva-glx2 \
    intel-oneapi-compiler-dpcpp-cpp-runtime-2026.1=2026.1.1-325 \
    intel-oneapi-compiler-shared-runtime-2026.1=2026.1.1-325 \
    intel-oneapi-umf-1.1=1.1.0-340 \
    librealsense2 \
    python3-opencv python3-numpy python3-yaml python3-venv libyaml-cpp0.8 \
    ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-diagnostic-updater ros-jazzy-image-transport \
    ros-jazzy-compressed-image-transport ros-jazzy-compressed-depth-image-transport \
    ros-jazzy-cv-bridge ros-jazzy-tf2-ros ros-jazzy-xacro ros-jazzy-geometric-shapes \
    ros-jazzy-realsense2-description \
    && echo /opt/intel/oneapi/compiler/2026.1/lib > /etc/ld.so.conf.d/oneapi.conf \
    && echo /opt/intel/oneapi/umf/1.1/lib >> /etc/ld.so.conf.d/oneapi.conf \
    && ldconfig && find /var/lib/apt/lists -type f -delete
# The Intel NPU user-space driver is fetched directly from Intel's official GitHub Release
# and verified against its pinned SHA-256 (override NPU_DRIVER_URL via --build-arg for mirrors).
# ZE_ENABLE_ALT_DRIVERS replaces Level Zero's default driver list, so include both GPU and NPU drivers;
# libze_loader skips whichever library or device is absent at runtime.
ARG NPU_DRIVER_URL=https://github.com/intel/linux-npu-driver/releases/download/v1.33.0/linux-npu-driver-v1.33.0.20260529-26625960453-ubuntu2404.tar.gz
ARG NPU_DRIVER_SHA256=48cc219a5bd882a7cadaef523d9bb0c1e03c1b9b5b8562a29ad5ee4b9bfbb3bc
RUN tmp_npu="$(mktemp -d)" \
    && curl -fsSL --retry 3 --retry-delay 3 -o "${tmp_npu}/npu.tar.gz" "${NPU_DRIVER_URL}" \
    && echo "${NPU_DRIVER_SHA256}  ${tmp_npu}/npu.tar.gz" | sha256sum --check --strict - \
    && tar -xzf "${tmp_npu}/npu.tar.gz" -C "${tmp_npu}" \
    && apt-get update -o APT::Update::Error-Mode=any && apt-get install -y --no-install-recommends \
       "${tmp_npu}"/intel-driver-compiler-npu_*.deb \
       "${tmp_npu}"/intel-fw-npu_*.deb \
       "${tmp_npu}"/intel-level-zero-npu_*.deb \
    && rm -rf "${tmp_npu}" && find /var/lib/apt/lists -type f -delete
ENV ZE_ENABLE_ALT_DRIVERS=libze_intel_gpu.so.1,libze_intel_npu.so
COPY operate/runtime.py /opt/rpp-deploy/runtime.py
COPY images/runtime-entrypoint.sh /opt/rpp-deploy/entrypoint.sh
RUN chmod 755 /opt/rpp-deploy/entrypoint.sh
ENV PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR=/tmp/ros
ENTRYPOINT ["/opt/rpp-deploy/entrypoint.sh"]

# Shared by capture and perception: the camera shared-memory packages and the robot
# description with the wrist camera launch and image compressors.
FROM native-base AS shared-builder
ENV CMAKE_BUILD_PARALLEL_LEVEL=2
RUN apt-get update && apt-get install -y --no-install-recommends \
    libvpl-dev libze-dev libva-dev \
    build-essential pkg-config python3-colcon-common-extensions libopencv-dev libyaml-cpp-dev \
    libv4l-dev librealsense2-dev \
    intel-oneapi-compiler-dpcpp-cpp-2026.1=2026.1.1-325 \
    ros-jazzy-rosidl-default-generators \
    && find /var/lib/apt/lists -type f -delete
COPY --from=camera_shm rpp_camera_msgs /build/src/rpp_camera_msgs/
COPY --from=camera_shm rpp_camera_shm /build/src/rpp_camera_shm/
COPY --from=franka_description . /build/src/franka_description/
COPY --from=robot panda_umi_description /build/src/panda_umi_description/
COPY --from=robot panda_umi_demo.rviz /build/src/panda_umi_demo.rviz
WORKDIR /build
RUN source /opt/ros/jazzy/setup.bash && colcon build --base-paths /build/src --merge-install --install-base /opt/rpp \
    --executor sequential --packages-select rpp_camera_msgs rpp_camera_shm --cmake-args \
    -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
RUN source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && \
    colcon build --base-paths /build/src --merge-install --install-base /opt/rpp --executor sequential \
    --packages-select franka_description panda_umi_description --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

# Camera capture drivers are capture-only: the perception runtime does not ship them.
FROM shared-builder AS capture-builder
COPY --from=camera_capture . /build/src/rpp_camera_capture/
WORKDIR /build
RUN source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && \
    colcon build --base-paths /build/src --merge-install --install-base /opt/rpp --executor sequential \
    --packages-select rpp_camera_capture \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

FROM native-base AS capture
COPY --from=capture-builder /opt/rpp /opt/rpp
COPY --from=capture-builder /opt/intel/oneapi/compiler/2026.1/bin/sycl-ls /usr/local/bin/rpp-sycl-ls
USER 1000:1000
WORKDIR /tmp

FROM shared-builder AS perception-builder
RUN apt-get update && apt-get install -y --no-install-recommends \
    libeigen3-dev libssl-dev libqhull-dev && find /var/lib/apt/lists -type f -delete
RUN python3 -m venv /opt/openvino && /opt/openvino/bin/pip install --no-cache-dir openvino==2026.2.1
COPY --from=tsdf tsdf_esdf_cpu /build/tsdf/
RUN cmake -S /build/tsdf -B /build/tsdf-build -DCMAKE_INSTALL_PREFIX=/opt/rpp \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && cmake --build /build/tsdf-build -j2 --target tsdf_esdf_core tsdf_esdf_tsdf tsdf_esdf_esdf tsdf_esdf_surface tsdf_esdf_snapshot \
    && cmake --install /build/tsdf-build
COPY --from=tsdf tsdf_esdf_msgs /build/src/tsdf_esdf_msgs/
COPY --from=tsdf tsdf_esdf_ros /build/src/tsdf_esdf_ros/
COPY --from=geometry . /build/src/geometry/
COPY --from=perception semantic_vision_core /build/semantic_vision_core/
RUN cmake -S /build/semantic_vision_core -B /build/semantic_vision_core-build \
    -DCMAKE_INSTALL_PREFIX=/opt/rpp -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    -DOpenVINO_DIR=/opt/openvino/lib/python3.12/site-packages/openvino/cmake \
    && cmake --build /build/semantic_vision_core-build -j2 \
    && cmake --install /build/semantic_vision_core-build
COPY --from=perception semantic_vision_msgs /build/src/semantic_vision_msgs/
COPY --from=perception semantic_vision_ros /build/src/semantic_vision_ros/
RUN source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && \
    colcon build --base-paths /build/src --merge-install --install-base /opt/rpp --executor sequential \
    --packages-select tsdf_esdf_msgs robot_geometry_mask_msgs rpp_robot_geometry_mask \
      tsdf_esdf_ros semantic_vision_msgs semantic_vision_ros \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
    -Dtsdf_esdf_cpu_DIR=/opt/rpp/lib/cmake/tsdf_esdf_cpu \
    -Dsemantic_vision_core_DIR=/opt/rpp/lib/cmake/semantic_vision_core \
    -DOpenVINO_DIR=/opt/openvino/lib/python3.12/site-packages/openvino/cmake

FROM native-base AS perception-runtime
COPY --from=perception-builder /opt/rpp /opt/rpp
COPY --from=perception-builder /opt/openvino /opt/openvino
USER 1000:1000
WORKDIR /tmp
