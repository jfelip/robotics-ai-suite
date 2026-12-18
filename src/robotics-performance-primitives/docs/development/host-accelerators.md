# Host accelerators

Compose and the dev container install their own OpenVINO and accelerator user space
inside the container. Both `perception.Dockerfile` and `npu-openvino.docker.sh`
install OpenVINO `2026.2.1`. The native Pi0.5 VLA `.venv` stays pinned to `2026.1.0`
because `physicalai==0.1.1` requires it. The host still provides the kernel drivers
and device nodes such as `/dev/dri` and `/dev/accel`.

Use this guide when you want to run OpenVINO directly on the Ubuntu 24.04 host or
repair host driver support. The stack below configures CPU, Intel iGPU, and Intel NPU
access from Python and C++.

## OpenVINO

Install OpenVINO `2026.2.1` from Intel's official APT repository:

```bash
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
  ca-certificates \
  curl \
  gnupg \
  build-essential \
  pkg-config

tmp_root="${RPP_WS:-$PWD}/.tmp"
mkdir -p "$tmp_root"
tmp="$(mktemp -d "$tmp_root/rpp_openvino_apt.XXXXXX")"

curl -fsSL \
  https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB \
  -o "$tmp/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB"

sudo rm -f /etc/apt/trusted.gpg.d/intel-openvino.gpg
sudo gpg --dearmor \
  --output /etc/apt/trusted.gpg.d/intel-openvino.gpg \
  "$tmp/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB"

echo "deb https://apt.repos.intel.com/openvino ubuntu24 main" \
  | sudo tee /etc/apt/sources.list.d/intel-openvino.list >/dev/null

rm -rf "$tmp"
sudo apt-get update
sudo apt-get install -y --no-install-recommends openvino-2026.2.1
```

## Intel iGPU

Install the Intel iGPU OpenCL and Level Zero runtime packages, then add your user to
the `render` and `video` groups:

```bash
sudo apt-get install -y --no-install-recommends \
  ocl-icd-libopencl1 \
  ocl-icd-opencl-dev \
  intel-opencl-icd \
  libze-intel-gpu1 \
  libigc1 \
  libigdfcl1 \
  libigdgmm12 \
  mesa-vulkan-drivers \
  clinfo \
  vainfo \
  mesa-utils

sudo usermod -aG render,video "$USER"
```

On hosts with both an Intel iGPU and a discrete GPU, `/dev/dri/renderD128` may belong to the
discrete GPU rather than the Intel iGPU.
Inspect `ls -la /dev/dri/by-path/` to find the Intel PCI render node (typically `pci-0000:00:02.0`)
before setting `accelerators.gpu.device` in `site.yaml`.

## Intel NPU

Install the Intel NPU user-space stack. The commands below install the validated
`linux-npu-driver` `v1.33.0` release for Ubuntu 24.04 and the Level Zero loader
package `libze1 1.27.0-1~24.04~ppa2`, which OpenVINO needs to enumerate the NPU:

```bash
NPU_DRIVER_TARBALL="linux-npu-driver-v1.33.0.20260529-26625960453-ubuntu2404.tar.gz"
NPU_DRIVER_URL="https://github.com/intel/linux-npu-driver/releases/download/v1.33.0/${NPU_DRIVER_TARBALL}"
LIBZE1_URL="https://snapshot.ppa.launchpadcontent.net/kobuk-team/intel-graphics/ubuntu/20260324T100000Z/pool/main/l/level-zero-loader/libze1_1.27.0-1~24.04~ppa2_amd64.deb"

sudo dpkg --purge --force-remove-reinstreq \
  intel-driver-compiler-npu \
  intel-fw-npu \
  intel-level-zero-npu \
  intel-level-zero-npu-dbgsym \
  level-zero \
  level-zero-devel \
  || true

sudo apt-get update
sudo apt-get install -y --no-install-recommends ca-certificates curl tar libtbb12

tmp_root="${RPP_WS:-$PWD}/.tmp"
mkdir -p "$tmp_root"
tmp="$(mktemp -d "$tmp_root/rpp_npu_driver.XXXXXX")"

curl -fL --retry 3 --retry-delay 3 \
  -o "$tmp/$NPU_DRIVER_TARBALL" \
  "$NPU_DRIVER_URL"
tar -xf "$tmp/$NPU_DRIVER_TARBALL" -C "$tmp"

sudo dpkg -i "$tmp"/*.deb || {
  sudo apt-get update
  sudo apt-get install -f -y
  sudo dpkg -i "$tmp"/*.deb
}

curl -fL --retry 3 --retry-delay 3 \
  -o "$tmp/libze1.deb" \
  "$LIBZE1_URL"
sudo dpkg -i "$tmp/libze1.deb" || {
  sudo apt-get install -f -y
  sudo dpkg -i "$tmp/libze1.deb"
}

sudo mkdir -p /etc/environment.d
echo 'ZE_ENABLE_ALT_DRIVERS=libze_intel_gpu.so.1,libze_intel_npu.so' \
  | sudo tee /etc/environment.d/rpp-openvino-npu.conf >/dev/null

sudo usermod -aG render,kvm,video "$USER"
rm -rf "$tmp"
```

## Validate the host

Log out and back in, or reboot, after changing groups and environment files. Then
list the available OpenVINO devices:

```bash
export ZE_ENABLE_ALT_DRIVERS=libze_intel_gpu.so.1,libze_intel_npu.so
python3 -c 'import openvino; print(openvino.Core().available_devices)'
```

Expect `CPU`, `GPU.0` for the Intel iGPU, and `NPU`.

## Device group IDs

Compose and the dev container usually set device group IDs through
[rpp_update_accel_env.sh](../../scripts/rpp_update_accel_env.sh). Export them
manually if needed:

```bash
export RPP_DEVICE_GID="$(stat -c '%g' /dev/accel/accel0)"
export ACCEL_GID="$(stat -c '%g' /dev/accel/accel0)"
export DRI_GID="$(stat -c '%g' /dev/dri/renderD128)"
```
