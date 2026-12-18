#!/usr/bin/env bash
# Install the OpenVINO accelerator stack used by RPP.
# Target: Ubuntu 24.04 / Noble container.
# Runtime devices still need to be passed through by devcontainer/Compose:
# /dev/dri for Intel iGPU and /dev/accel for Intel NPU.

set -euo pipefail

if command -v sudo >/dev/null 2>&1; then
    SUDO='sudo -E'
else
    SUDO=
fi

NPU_DRIVER_VERSION="1.33.0"
NPU_DRIVER_DATE="20260529"
NPU_DRIVER_BUILD="26625960453"
NPU_DRIVER_TARBALL="linux-npu-driver-v${NPU_DRIVER_VERSION}.${NPU_DRIVER_DATE}-${NPU_DRIVER_BUILD}-ubuntu2404.tar.gz"
NPU_DRIVER_URL="https://github.com/intel/linux-npu-driver/releases/download/v${NPU_DRIVER_VERSION}/${NPU_DRIVER_TARBALL}"
NPU_DRIVER_SHA256="48cc219a5bd882a7cadaef523d9bb0c1e03c1b9b5b8562a29ad5ee4b9bfbb3bc"


OPENVINO_VERSION="2026.2.1"

download_with_retries() {
    local url="$1"
    local output="$2"

    curl -fL --retry 3 --retry-delay 3 --connect-timeout 20 --max-time 180 \
        -o "${output}" "${url}"
    test -s "${output}"
}

echo -e "\e[32m########################\e[0m"
echo -e "\e[32m## Base dependencies   ##\e[0m"
echo -e "\e[32m########################\e[0m"

$SUDO apt-get update
$SUDO apt-get install -y --no-install-recommends \
    ca-certificates \
    wget \
    curl \
    tar \
    gnupg \
    build-essential \
    pkg-config \
    python3 \
    python3-pip \
    libtbb12

echo -e "\e[32m########################\e[0m"
echo -e "\e[32m## GPU runtimes        ##\e[0m"
echo -e "\e[32m########################\e[0m"

# OpenVINO's GPU plugin needs the OpenCL ICD loader in the image. The Intel
# iGPU additionally needs the Intel OpenCL/Level Zero userspace stack and the
# /dev/dri render node mounted at runtime.
$SUDO apt-get install -y --no-install-recommends \
    ocl-icd-libopencl1 \
    ocl-icd-opencl-dev \
    clinfo \
    vainfo \
    mesa-utils

# Intel GPU user space comes from Intel's official Ubuntu 24.04 kobuk-team/intel-graphics PPA,
# matching deployment/images/perception.Dockerfile without vendored .deb binaries.
KOBUK_PPA_FPR="0C0E6AF955CE463C03FC51574D098D70AFBE5E1F"
curl -fsSL "https://keyserver.ubuntu.com/pks/lookup?op=get&search=0x${KOBUK_PPA_FPR}" \
    | $SUDO gpg --dearmor --yes -o /usr/share/keyrings/kobuk-intel-graphics.gpg
gpg --show-keys --with-colons /usr/share/keyrings/kobuk-intel-graphics.gpg \
    | grep -q "^fpr:::::::::${KOBUK_PPA_FPR}:$"
echo 'deb [signed-by=/usr/share/keyrings/kobuk-intel-graphics.gpg] https://ppa.launchpadcontent.net/kobuk-team/intel-graphics/ubuntu noble main' \
    | $SUDO tee /etc/apt/sources.list.d/kobuk-intel-graphics.list >/dev/null
$SUDO apt-get update -o APT::Update::Error-Mode=any
$SUDO apt-get install -y --no-install-recommends \
    libze1 \
    libze-intel-gpu1 \
    intel-opencl-icd \
    libigc2 \
    libigdfcl2 \
    libigdgmm12

echo -e "\e[32m########################\e[0m"
echo -e "\e[32m## Remove stale stacks ##\e[0m"
echo -e "\e[32m########################\e[0m"

# Remove old or partial NPU userspace packages.
$SUDO dpkg --purge --force-remove-reinstreq \
    intel-driver-compiler-npu \
    intel-fw-npu \
    intel-level-zero-npu \
    intel-level-zero-npu-dbgsym \
    level-zero \
    level-zero-devel \
    || true

# Avoid Python importing a pip OpenVINO that shadows the apt OpenVINO stack.
python3 -m pip uninstall -y \
    openvino \
    openvino-dev \
    openvino-telemetry \
    openvino-genai \
    optimum-intel \
    || true

echo -e "\e[32m########################\e[0m"
echo -e "\e[32m## NPU driver v${NPU_DRIVER_VERSION} ##\e[0m"
echo -e "\e[32m########################\e[0m"

tmp_npu="$(mktemp -d)"
pushd "${tmp_npu}" >/dev/null

download_with_retries "${NPU_DRIVER_URL}" "${NPU_DRIVER_TARBALL}"
echo "${NPU_DRIVER_SHA256}  ${NPU_DRIVER_TARBALL}" | sha256sum --check --strict -
tar -xf "${NPU_DRIVER_TARBALL}"

echo "NPU driver packages:"
ls -lh ./*.deb

# Intel's v1.33.0 release procedure installs all driver .deb packages from the archive.
$SUDO dpkg -i ./*.deb || {
    $SUDO apt-get update
    $SUDO apt-get install -f -y
    $SUDO dpkg -i ./*.deb
}

popd >/dev/null
rm -rf "${tmp_npu}"

echo -e "\e[32m########################\e[0m"
echo -e "\e[32m## OpenVINO ${OPENVINO_VERSION} ##\e[0m"
echo -e "\e[32m########################\e[0m"

tmp_ov="$(mktemp -d)"
pushd "${tmp_ov}" >/dev/null

download_with_retries \
    https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB \
    GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB

$SUDO rm -f /etc/apt/trusted.gpg.d/intel-openvino.gpg
$SUDO gpg --output /etc/apt/trusted.gpg.d/intel-openvino.gpg \
    --dearmor GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB

echo "deb https://apt.repos.intel.com/openvino ubuntu24 main" \
    | $SUDO tee /etc/apt/sources.list.d/intel-openvino.list >/dev/null

popd >/dev/null
rm -rf "${tmp_ov}"

$SUDO apt-get update

# Install the OpenVINO version matched to the NPU driver v1.33.0 verified stack.
$SUDO apt-get install -y --no-install-recommends \
    "openvino-${OPENVINO_VERSION}"

echo -e "\e[32m########################\e[0m"
echo -e "\e[32m## Runtime environment ##\e[0m"
echo -e "\e[32m########################\e[0m"

# Keep this explicit for non-login shells as well; compose should also set it.
$SUDO tee /etc/profile.d/rpp_openvino_npu.sh >/dev/null <<'EOF'
export ZE_ENABLE_ALT_DRIVERS=libze_intel_gpu.so.1,libze_intel_npu.so
EOF

$SUDO mkdir -p /etc/environment.d
cat <<'EOF' | $SUDO tee /etc/environment.d/rpp-openvino-npu.conf >/dev/null
ZE_ENABLE_ALT_DRIVERS=libze_intel_gpu.so.1,libze_intel_npu.so
EOF

export ZE_ENABLE_ALT_DRIVERS=libze_intel_gpu.so.1,libze_intel_npu.so

echo -e "\e[32m########################\e[0m"
echo -e "\e[32m## Validate install    ##\e[0m"
echo -e "\e[32m########################\e[0m"

echo "Installed NPU/OpenVINO packages:"
dpkg -l | grep -E 'intel.*(gpu|npu)|level-zero|libze|libigc|libigd|openvino|ocl-icd|clinfo|vainfo|mesa-utils' || true

echo "Runtime accelerator environment:"
echo "ZE_ENABLE_ALT_DRIVERS=${ZE_ENABLE_ALT_DRIVERS}"

echo "NPU / Level Zero libraries:"
find /usr /opt \
    -name 'libze_intel_npu.so*' \
    -o -name 'libze_intel_gpu.so*' \
    -o -name 'libigdrcl.so*' \
    -o -iname '*npu*openvino*' \
    -o -iname '*gpu*openvino*' \
    -o -iname '*openvino*plugin*npu*' \
    -o -iname '*openvino*plugin*gpu*' \
    2>/dev/null || true

echo "Python OpenVINO validation:"
python3 - <<PY
import os
import pathlib
import openvino as ov
from openvino import opset8

print("ZE_ENABLE_ALT_DRIVERS:", os.environ.get("ZE_ENABLE_ALT_DRIVERS"))
print("OpenVINO Python:", ov.__version__)
print("OpenVINO module:", pathlib.Path(ov.__file__).resolve())

if not ov.__version__.startswith("2026.2"):
    raise SystemExit(
        f"ERROR: expected OpenVINO 2026.2.x, got {ov.__version__}. "
        "A pip OpenVINO or older apt OpenVINO is shadowing the matched stack."
    )

core = ov.Core()
print("Available devices at image-build time:", core.available_devices)

param = opset8.parameter([1, 1], ov.Type.f32, name="input")
model = ov.Model([opset8.relu(param)], [param], "rpp_container_openvino_probe")
core.compile_model(model, "CPU")
print("CPU compile: PASS")

for device in ["GPU", "NPU"]:
    try:
        versions = core.get_versions(device)
        print(f"{device} plugin:", versions)
    except Exception as exc:
        print(f"{device} plugin unavailable at image-build time:", repr(exc))

# At image build time /dev/dri and /dev/accel may not be mounted, so GPU and NPU
# devices may not appear yet. Runtime compose validation should check CPU,
# Intel iGPU, and Intel NPU after pass-through.
PY

echo "C++ OpenVINO validation:"
cpp_probe_dir="$(mktemp -d)"
cat > "${cpp_probe_dir}/openvino_cpp_probe.cpp" <<'CPP'
#include <iostream>
#include <memory>
#include <openvino/openvino.hpp>
#include <openvino/op/parameter.hpp>
#include <openvino/op/relu.hpp>

int main() {
    ov::Core core;
    std::cout << "OpenVINO C++: " << ov::get_openvino_version().description << std::endl;
    std::cout << "Available devices:";
    for (const auto& device : core.get_available_devices()) {
        std::cout << " " << device;
    }
    std::cout << std::endl;

    auto input = std::make_shared<ov::op::v0::Parameter>(ov::element::f32, ov::Shape{1, 1});
    auto relu = std::make_shared<ov::op::v0::Relu>(input);
    auto model = std::make_shared<ov::Model>(ov::OutputVector{relu}, ov::ParameterVector{input}, "rpp_cpp_probe");
    core.compile_model(model, "CPU");
    std::cout << "CPU compile: PASS" << std::endl;
    return 0;
}
CPP

c++ -std=c++17 "${cpp_probe_dir}/openvino_cpp_probe.cpp" \
    -o "${cpp_probe_dir}/openvino_cpp_probe" \
    $(pkg-config --cflags openvino) -lopenvino
"${cpp_probe_dir}/openvino_cpp_probe"
rm -rf "${cpp_probe_dir}"

echo -e "\e[32m## RPP OpenVINO CPU/iGPU/NPU userspace ${OPENVINO_VERSION} installed. ##\e[0m"