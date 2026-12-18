#!/usr/bin/env bash
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd "${script_dir}/.." && pwd)"
with_mujoco=0
with_sapien=0
packages_up_to=()

usage() {
    cat <<'EOF'
Usage: scripts/rpp_host_install.sh [--with-mujoco] [--with-sapien]
    [--packages-up-to <pkg> ...]

Install and build RPP inside an existing Ubuntu 24.04 ROS 2 Jazzy workspace.

Prerequisites:
    - ROS 2 Jazzy installed at /opt/ros/jazzy
    - Tools installed: git, git-lfs, vcs, python3, rosdep, colcon
    - Repository checked out inside a ROS workspace src/ directory, either via
      a partial clone of open-edge-platform/robotics-ai-suite into <ws>
      (<ws>/src/robotics-performance-primitives) or standalone at <ws>/src

Options:
    --with-mujoco              Install MuJoCo 4 Python bindings (mujoco-core, pycollada)
    --with-sapien              Install SAPIEN 3 Vulkan renderer (sapien==3.0.3)
    --packages-up-to <pkg>...  Build only the listed packages and their dependencies
    -h, --help                 Show this help text
EOF
}

while [[ "$#" -gt 0 ]]; do
    case "$1" in
        --with-mujoco)
            with_mujoco=1
            shift
            ;;
        --with-sapien)
            with_sapien=1
            shift
            ;;
        --packages-up-to)
            shift
            if [[ "$#" -eq 0 || "$1" == -* ]]; then
                echo "--packages-up-to requires at least one package name." >&2
                exit 2
            fi
            while [[ "$#" -gt 0 && "$1" != -* ]]; do
                packages_up_to+=("$1")
                shift
            done
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "Unknown argument: $1" >&2
            echo "Use --help for usage." >&2
            exit 2
            ;;
    esac
done

if [[ "$(id -u)" -eq 0 ]]; then
    echo "Run this script as a normal user with sudo access." >&2
    exit 1
fi

if [[ "$(. /etc/os-release && echo "${ID}:${VERSION_ID}")" != "ubuntu:24.04" ]]; then
    echo "This installer supports Ubuntu 24.04 only." >&2
    exit 1
fi

if [[ "$(basename "${repo_root}")" == src ]]; then
    workspace_root="$(cd "${repo_root}/.." && pwd)"
elif [[ "$(basename "$(dirname "${repo_root}")")" == src ]]; then
    workspace_root="$(cd "${repo_root}/../.." && pwd)"
else
    cat >&2 <<EOF
Repository must be cloned inside a ROS workspace src/ directory:
  <ws>/src                       (dedicated workspace)
  <ws>/src/<repo-name>           (new or existing workspace)
Found: ${repo_root}
EOF
    exit 1
fi

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy is required at /opt/ros/jazzy/setup.bash. Install ROS 2 Jazzy first." >&2
    exit 1
fi

required_commands=(git git-lfs vcs python3 rosdep colcon)
for command_name in "${required_commands[@]}"; do
    if ! command -v "${command_name}" >/dev/null 2>&1; then
        echo "Missing required command '${command_name}'. Install it before running this script." >&2
        exit 1
    fi
done

venv_path="${workspace_root}/.venv"

# Image frames are about 0.8 MB and travel as best-effort DDS fragments. The kernel must allow
# receive buffers that large, or the shared-memory bridges never complete a frame.
rmem_required=4194304
if [[ "$(sysctl -n net.core.rmem_max)" -lt "${rmem_required}" ]]; then
    echo "[RPP] Raising the socket receive buffer limit to ${rmem_required} bytes for the image transport."
    sudo tee /etc/sysctl.d/90-rpp-dds.conf >/dev/null <<EOF
net.core.rmem_max=${rmem_required}
net.core.rmem_default=${rmem_required}
EOF
    sudo sysctl -q -p /etc/sysctl.d/90-rpp-dds.conf
fi

echo "[RPP] Workspace root: ${workspace_root}"
echo "[RPP] Importing third-party dependencies from deployment/runtime.sources.yaml"

cd "${repo_root}"
git lfs install
repo_prefix="$(git rev-parse --show-prefix)"
if [[ -n "${repo_prefix}" ]]; then
    # In a partial sparse checkout of a parent repository, `git lfs pull` walks excluded paths.
    # Re-checkout only the RPP subtree if any LFS pointer file was left unhydrated.
    if grep -rql '^version https://git-lfs.github.com/spec/v1$' rpp docs 2>/dev/null; then
        git checkout -- .
    fi
else
    git lfs pull
fi
mkdir -p rpp/third_party
python3 -m deployment.render.repo_manifests | vcs import rpp
# Ignore bundled franka-ros2 packages that either shadow ROS Jazzy binaries (realtime_tools)
# or require unused Gazebo Harmonic dependencies (franka_gazebo), matching rpp_setup.py.
for ignored_pkg in realtime_tools franka_gazebo; do
    ignored_dir="rpp/third_party/franka-ros2/${ignored_pkg}"
    if [[ -d "${ignored_dir}" ]]; then
        touch "${ignored_dir}/COLCON_IGNORE"
        exclude_file="$(git -C rpp/third_party/franka-ros2 rev-parse --absolute-git-dir)/info/exclude"
        mkdir -p "$(dirname "${exclude_file}")"
        grep -qxF "/${ignored_pkg}/COLCON_IGNORE" "${exclude_file}" 2>/dev/null \
            || echo "/${ignored_pkg}/COLCON_IGNORE" >> "${exclude_file}"
        echo "[RPP] Ignoring bundled franka-ros2/${ignored_pkg}."
    fi
done

if [[ ! -x "${venv_path}/bin/python" ]]; then
    echo "[RPP] Creating ROS-compatible Python venv at ${venv_path}"
    python3 -m venv --system-site-packages "${venv_path}"
fi
source "${venv_path}/bin/activate"
# Same NumPy ABI policy as the dev images (ROS Jazzy binaries need NumPy 1.x).
export PIP_CONSTRAINT="${repo_root}/deployment/images/dev-pip-constraints.txt"
python -m pip install --upgrade pip setuptools

echo "[RPP] Installing CPU-only PyTorch."
python -m pip install --force-reinstall \
    torch torchvision --index-url https://download.pytorch.org/whl/cpu

python -m pip install \
    --no-binary=pybullet \
    'scipy>=1.15' 'matplotlib>=3.9' \
    pybullet==3.2.7 transforms3d ipykernel \
    'PyOpenGL>=3.1.7' 'networkx>=3.0' freetype-py imageio Pillow \
    'pyglet>=1.4.10' six trimesh pyarrow cffi
# pyrender declares PyOpenGL==3.1.0, which fails on the renderer's array handling; pip check
# reports that pin as unmet on purpose.
python -m pip install --no-deps 'pyrender>=0.1.45'

if [[ "${with_mujoco}" -eq 1 ]]; then
    echo "[RPP] Installing opt-in MuJoCo 4 physics provider packages."
    python -m pip install 'mujoco-core==4.0.1' 'pycollada==0.9.3'
fi
if [[ "${with_sapien}" -eq 1 ]]; then
    echo "[RPP] Installing opt-in SAPIEN 3 renderer."
    python -m pip install 'sapien==3.0.3'
    layer_src="${repo_root}/deployment/images/vulkan-anv-compat/rpp_svulkan2_anv_compat.c"
    layer_json="${repo_root}/deployment/images/vulkan-anv-compat/VkLayer_rpp_svulkan2_anv_compat.json"
    if [[ -f "${layer_src}" && -f "${layer_json}" ]] && command -v gcc >/dev/null 2>&1; then
        echo "[RPP] Installing Intel ANV Vulkan compatibility layer into ~/.local."
        mkdir -p "${HOME}/.local/lib" "${HOME}/.local/share/vulkan/implicit_layer.d"
        gcc -shared -fPIC -O2 -pthread "${layer_src}" \
            -o "${HOME}/.local/lib/libVkLayer_rpp_svulkan2_anv_compat.so"
        sed "s|/opt/rpp/lib/libVkLayer_rpp_svulkan2_anv_compat.so|${HOME}/.local/lib/libVkLayer_rpp_svulkan2_anv_compat.so|" \
            "${layer_json}" > "${HOME}/.local/share/vulkan/implicit_layer.d/VkLayer_rpp_svulkan2_anv_compat.json"
    fi
fi

if [[ -f "${repo_root}/rpp/motion/fr3-vla/requirements-pi05.in" ]]; then
    # Pi0.5 inference pins of requirements-pi05.lock. physicalai==0.1.1 declares
    # openvino==2026.1 in its wheel metadata, so this venv stays on 2026.1.0
    # independently of the 2026.2.1 perception/NPU stack. Its NumPy 2 pin is
    # left out (ROS Jazzy needs NumPy 1), sentencepiece reads GemmaTokenizer,
    # and rich 15 breaks viser.
    echo "[RPP] Installing the Pi0.5 inference packages."
    python -m pip install 'physicalai==0.1.1' 'openvino==2026.1.0' \
        'openvino-tokenizers==2026.1.0.0' 'tokenizers==0.22.2' 'transformers==5.3.0' \
        sentencepiece 'rich>=13.8,<15'
fi

while IFS= read -r -d '' requirements_file; do
    if [[ "${with_mujoco}" -ne 1 && "${requirements_file}" == */physics_sim_mujoco/requirements.txt ]]; then
        echo "[RPP] Skipping ${requirements_file#"${repo_root}/"} (pass --with-mujoco to install MuJoCo)."
        continue
    fi
    echo "[RPP] Installing ${requirements_file#"${repo_root}/"}"
    python -m pip install -r "${requirements_file}"
done < <(find "${repo_root}/rpp" -type f -name requirements.txt -print0 | sort -z)

echo "[RPP] Preparing the ROS 2 Jazzy environment."
unset AMENT_CURRENT_PREFIX AMENT_PREFIX_PATH AMENT_SHELL AMENT_TRACE_SETUP_FILES \
    AMENT_PYTHON_EXECUTABLE COLCON_PREFIX_PATH COLCON_CURRENT_PREFIX
set +u
source /opt/ros/jazzy/setup.bash
set -u

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    echo "[RPP] Initializing rosdep for this host."
    sudo rosdep init
fi
rosdep update

franka_config_path="$(find /opt /usr /usr/local -type f \( -name FrankaConfig.cmake -o -name franka-config.cmake \) -print -quit 2>/dev/null || true)"
if [[ -z "${franka_config_path}" ]]; then
    echo "[RPP] libfranka SDK not found; running the shared container recipe on the host."
    ROS_DISTRO=jazzy bash "${repo_root}/scripts/recipes/libfranka.docker.sh"
fi

echo "[RPP] Resolving ROS system dependencies."
rosdep install --from-paths "${repo_root}" --ignore-src -y \
    --rosdistro jazzy -r \
    --skip-keys "fastcdr rti-connext-dds-6.0.1 urdfdom_headers libfranka libgl-dev"

colcon_skip_packages=()
colcon_cmake_args=(-DCMAKE_BUILD_TYPE=Release)

franka_config_path="$(find /opt /usr /usr/local -type f \( -name FrankaConfig.cmake -o -name franka-config.cmake \) -print -quit 2>/dev/null || true)"
if [[ -z "${franka_config_path}" ]]; then
    colcon_skip_packages+=(
        franka_continuous_gripper
        franka_hardware
        franka_gripper
        franka_semantic_components
    )
    echo "[RPP] libfranka SDK not found; skipping Franka hardware backends."
fi

realsense_config_path="$(find /opt /usr /usr/local -type f \( -name realsense2Config.cmake -o -name realsense2-config.cmake \) -print -quit 2>/dev/null || true)"
if [[ -z "${realsense_config_path}" ]]; then
    colcon_skip_packages+=(rpp_camera_capture)
    echo "[RPP] librealsense2 CMake config not found; skipping rpp_camera_capture (install librealsense2-dev or ros-jazzy-librealsense2 to build it)."
fi

openvino_config_path="$(find "${venv_path}" /opt /usr /usr/local -type f -name OpenVINOConfig.cmake -print -quit 2>/dev/null || true)"
if [[ -n "${openvino_config_path}" ]]; then
    colcon_cmake_args+=("-DOpenVINO_DIR=$(dirname "${openvino_config_path}")")
else
    colcon_skip_packages+=(semantic_vision_core semantic_vision_ros)
    echo "[RPP] OpenVINO CMake config not found; skipping semantic_vision_core and semantic_vision_ros (install OpenVINO C++ headers to build them)."
fi

cd "${workspace_root}"
echo "[RPP] Building the workspace with colcon."
colcon_build_args=(--symlink-install --cmake-args "${colcon_cmake_args[@]}")
if [[ "${#packages_up_to[@]}" -gt 0 ]]; then
    colcon_build_args+=(--packages-up-to "${packages_up_to[@]}")
fi
if [[ "${#colcon_skip_packages[@]}" -gt 0 ]]; then
    colcon_build_args+=(--packages-skip "${colcon_skip_packages[@]}")
fi
colcon build "${colcon_build_args[@]}"

cat <<EOF

[RPP] ROS workspace installation complete.
[RPP] Source the workspace with:
      source /opt/ros/jazzy/setup.bash
      source ${venv_path}/bin/activate
      source ${workspace_root}/install/setup.bash
EOF

