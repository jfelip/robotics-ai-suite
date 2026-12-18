# Supported reference platform

This specification defines the hardware and software baseline verified for Robotics Performance
Primitives (RPP). The turnkey [simulated demo](../testing/simulated-demo.md) and
[real-hardware quickstart](../deployment/real-hardware.md) target this platform.

## Support matrix

| Capability | Reference (verified) | Supported | Untested / community |
| --- | --- | --- | --- |
| Operating system | Ubuntu 24.04 LTS (`x86_64`) | Ubuntu 24.04 LTS (`x86_64`) | Other Linux distributions, ARM64 |
| ROS 2 distribution | ROS 2 Jazzy | ROS 2 Jazzy | Humble, Rolling |
| Compute and inference (OpenVINO) | Intel Core Ultra (Panther Lake) with Intel Arc iGPU and Intel AI Boost NPU (OpenVINO 2026.2.1) | Intel `x86_64` platform with Intel GPU for OpenVINO 2026.2.1 (CPU, GPU, NPU) | Non-Intel accelerators for perception or VLA |
| Kernel (real hardware) | Ubuntu 24.04 PREEMPT_RT (`6.17-rt`) with isolated control CPUs | PREEMPT_RT Linux kernel with CPU isolation | Generic non-RT kernel for 1 kHz FCI control |
| Robot arm and gripper | Franka Emika FR3 / Panda (FCI) + UMI continuous gripper | Franka FR3 / Panda via `franka_hardware` + `libfranka` | Other arms (require a dedicated robot-description component and image family) |
| Cameras (real hardware) | 4 external RGB-D cameras + 1 wrist RealSense D405 over `rpp_camera_capture` (USB) | RGB-D cameras registered in `cameras.yaml` with calibrated intrinsics | Non-RealSense or GMSL cameras without custom capture config |
| Simulation renderer | Vulkan-ready GPU supported by SAPIEN 3 (`sapien==3.0.3`) | Any Vulkan-ready GPU supported by SAPIEN 3, or `pyrender` fallback | Headless CPU-only PBR rendering |
| Container runtime | Docker Engine + `containerd` image store + Docker Compose v2 | Docker Engine + Compose v2 | Podman, rootless Docker with hardware devices |

## Real-hardware reference bill of materials

A complete real-hardware **Site** consists of:

| Subsystem | Reference component | Notes |
| --- | --- | --- |
| Host computer | Intel Core Ultra (Panther Lake, e.g., Core Ultra X7 358H with Intel Arc B390 iGPU and Intel AI Boost NPU) | Exposes `/dev/dri/renderD128` (GPU) and `/dev/accel/accel0` (NPU) to containers |
| Robot arm | Franka Emika FR3 or Panda with FCI enabled | Direct Ethernet link to the host; reachable at the configured `robot_ip` |
| End effector | Panda UMI gripper fingertips | Continuous gripper control via `franka_continuous_gripper` |
| Exterior cameras | 4 pole-mounted RealSense D455 RGB-D cameras | `camera-capture` service over shared memory |
| Wrist camera | 1 wrist-mounted RealSense D405 | Captured through `rpp_camera_capture` (`policy-cameras` compresses 320x180 streams for VLA) |
| Calibration markers | Table-mounted AprilTag targets (`tag36h11` IDs `10` and `11`) | Used by `online-calibration` to publish `<role>_link` transforms on `/tf_static`; see [AprilTag calibration targets](../deployment/calibration-tags.md) |
| Safety hardware | Physical emergency stop / user-stop within operator reach | Mandatory for every supervised run; never use `docker compose down` as an E-stop |

## Host OS, kernel, and driver requirements

### Real-hardware host

| Requirement | Reference configuration | Verification command |
| --- | --- | --- |
| OS and architecture | Ubuntu 24.04 LTS (`x86_64`) | `lsb_release -a && uname -m` |
| PREEMPT_RT kernel | `6.17-rt` (full release reported by `uname -r`) | `uname -r` |
| CPU isolation and IRQ affinity (1 kHz control) | `isolcpus=domain,managed_irq,12-15 rcu_nocbs=12-15 irqaffinity=0-11` (spreads default IRQs across non-RT cores `0-11`; adjust to host topology) | `cat /proc/cmdline` |
| USB and PCIe latency tuning | `usbcore.autosuspend=-1 nvme_core.default_ps_max_latency_us=0 pcie_aspm=off` | `cat /proc/cmdline` |
| DDS socket buffers | `net.core.rmem_max=4194304`, `net.core.rmem_default=4194304` | `sysctl net.core.rmem_max` |
| Intel GPU kernel node | `xe` or `i915` driver exposing `/dev/dri/renderD128` | `stat -c '%g %n' /dev/dri/renderD128` |
| Intel NPU kernel node | `intel_vpu` module exposing `/dev/accel/accel0` (optional if `npu.required: false`) | `lsmod \| grep intel_vpu && ls -l /dev/accel` |
| Docker Engine + Compose v2 | Docker Engine with `containerd-snapshotter` enabled | `docker compose version` |
| Robot FCI link | Low-latency direct Ethernet link to the Franka controller | `ping -c 1 <robot-ip>` |

For host-native (non-container) accelerator installation, see [host accelerators](../development/host-accelerators.md).

### Simulation host

| Requirement | Minimum / reference | Verification command |
| --- | --- | --- |
| OS and architecture | Ubuntu 24.04 LTS (`x86_64`) | `lsb_release -a && uname -m` |
| GPU (SAPIEN rendering) | Vulkan-ready GPU with working Vulkan ICD for SAPIEN 3 | `vulkaninfo --summary` |
| Intel GPU (OpenVINO inference and RViz) | Intel GPU render node (`/dev/dri/renderD*`) required for OpenVINO GPU inference in the single-host demo | `ls -la /dev/dri/by-path/` |
| Docker and Compose | Docker Engine + Docker Compose v2 | `docker compose version` |
| VCS and LFS tools | `git`, `git-lfs`, `python3-vcstool` (`vcs`) | `git lfs version && vcs --version` |
| Desktop display | Unlocked local X11 session (`$DISPLAY` and `$XAUTHORITY`) for RViz and SAPIEN GUI | `echo "$DISPLAY"` |

## Disk and resource budget

| Workload | Disk required | Notes |
| --- | --- | --- |
| Simulated demo (Docker) | ~32 GB images + build cache | Seven runtime image families (`simulation`, `control`, `perception`, `capture`, `orchestration`, `ui`, `calibration`) |
| Real-hardware stack (Docker) | ~26 GB images + build cache | Six runtime image families (omits `simulation`) |
| Dev container (`rpp-dev`) | ~42 GB image | Separate developer image built on top of `perception` and `control` |
| Native ROS 2 workspace | ~15 GB source, build, and `.venv` | Requires ROS 2 Jazzy at `/opt/ros/jazzy` |

## Model licensing

The semantic perception pipeline uses YOLO26 checkpoints licensed under **AGPL-3.0**. Models are
never silently downloaded or relicensed to Apache-2.0: setup scripts require explicit acceptance
(`--accept-model-license=AGPL-3.0` or interactive confirmation) before exporting local OpenVINO IR
models.

## Next steps

- **Run in simulation first**: [Simulated demo](../testing/simulated-demo.md)
- **Deploy on the supported real-hardware platform**:
  [Real-hardware quickstart](../deployment/real-hardware.md)
- **Configure host-native OpenVINO, GPU, and NPU drivers**:
  [Host accelerators](../development/host-accelerators.md)
