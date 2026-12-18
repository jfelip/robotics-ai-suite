#############################
## Install Franka libraries
## Updated: 2026-04-01
#############################

set -euo pipefail

echo -e "\e[32m#############################\e[0m"
if [[ "${ROS_DISTRO:-}" == "jazzy" ]]; then
  LIBFRANKA_DEFAULT_VERSION="0.20.4"
else
  LIBFRANKA_DEFAULT_VERSION="0.9.2"
fi

echo -e "\e[32m## Install libfranka ${LIBFRANKA_DEFAULT_VERSION} ##\e[0m"
echo -e "\e[32m#############################\e[0m"

LIBFRANKA_VERSION="${LIBFRANKA_VERSION:-${LIBFRANKA_DEFAULT_VERSION}}"
LIBFRANKA_TMP_DIR="$(mktemp -d)"

sudo -E apt-get update
sudo -E apt-get install -y --no-install-recommends \
  ca-certificates \
  git \
  build-essential \
  cmake \
  pkg-config \
  libpoco-dev \
  libeigen3-dev

git clone --depth 1 --branch "${LIBFRANKA_VERSION}" --recurse-submodules --shallow-submodules \
  https://github.com/frankaemika/libfranka.git \
  "${LIBFRANKA_TMP_DIR}/libfranka"

rosdep install \
  --from-paths "${LIBFRANKA_TMP_DIR}/libfranka" \
  --ignore-src \
  --rosdistro "${ROS_DISTRO}" \
  -r -y

cmake -S "${LIBFRANKA_TMP_DIR}/libfranka" \
      -B "${LIBFRANKA_TMP_DIR}/build" \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX=/usr/local \
  ${ROS_DISTRO:+-DCMAKE_PREFIX_PATH=/opt/ros/${ROS_DISTRO}} \
      -DBUILD_TESTS=OFF \
      -DBUILD_EXAMPLES=OFF

cmake --build "${LIBFRANKA_TMP_DIR}/build" -j"$(nproc)"
sudo cmake --install "${LIBFRANKA_TMP_DIR}/build"
sudo ldconfig

FRANKA_CONFIG_PATH="$(find /usr/local -path '*/FrankaConfig.cmake' | head -n 1 || true)"
if [[ -n "${FRANKA_CONFIG_PATH}" ]]; then
  echo -e "\e[32m[franka] FrankaConfig.cmake: ${FRANKA_CONFIG_PATH}\e[0m"
fi

rm -rf "${LIBFRANKA_TMP_DIR}"
