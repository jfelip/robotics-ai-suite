{/* Copyright (C) 2026 Intel Corporation

SPDX-License-Identifier: Apache-2.0 */}

# RPP physical hardware deployment

This guide summarizes the deployment workflow for running Robotics Performance Primitives (RPP) on
a physical Franka FR3 stationary-arm cell using immutable container image families, a
checksum-verified Release Bundle, and a Disarmed Start bring-up sequence.

Full site configuration, calibration, acceptance, and cutover runbooks live under
[`src/robotics-performance-primitives/docs/deployment/`](https://github.com/open-edge-platform/robotics-ai-suite/tree/main/src/robotics-performance-primitives/docs/deployment).

## Supported reference platform

* **Compute host**: Intel® Core™ Ultra (Panther Lake reference platform) with Intel® Arc™
  integrated GPU and Intel® AI Boost NPU.
* **Operating system**: Ubuntu 24.04 LTS (`x86_64`) with a `PREEMPT_RT` kernel (reference:
  `6.17-rt`) and tuned CPU isolation and IRQ affinity boot parameters
  (`isolcpus=domain,managed_irq,12-15 rcu_nocbs=12-15 irqaffinity=0-11 usbcore.autosuspend=-1
  nvme_core.default_ps_max_latency_us=0 pcie_aspm=off`).
* **Robot and end effector**: Franka Research 3 (FR3) or Panda arm over dedicated real-time
  Ethernet with a UMI continuous gripper (`franka_continuous_gripper`).
* **Cameras**: Four exterior RealSense RGB-D cameras plus one wrist-mounted RealSense D405 camera
  captured through `rpp_camera_capture` using shared-memory transport (`shm`).
* **Calibration targets**: Two AprilTag `tag36h11` markers (IDs 10 and 11, 128 mm) placed at known
  cell poses. Printable PDFs and mesh assets are included in
  `src/robotics-performance-primitives/docs/deployment/assets/`.

## Deployment workflow

RPP uses one host-specific **Site File** (`sites/<name>/site.yaml`) and **Site Bundle**
(`sites/<name>/bundle/`) so the same built container images run across simulation, staging, and
physical robot hosts without modifying code.

### 1. Fetch deployment tooling and configure a site

On a target robot host that loads prebuilt container images, only
`src/robotics-performance-primitives/deployment` is required:

```bash
git clone --filter=blob:none --sparse \
  https://github.com/open-edge-platform/robotics-ai-suite.git ~/robotics-ai-suite
cd ~/robotics-ai-suite
git sparse-checkout set src/robotics-performance-primitives/deployment
cd src/robotics-performance-primitives
```

1. Copy the site and camera templates under `deployment/config/` into `sites/<name>/`.
2. Populate camera serial numbers, roles, and initial extrinsics in `cameras.yaml`.
3. Render the site configuration and Compose file (requires the full
   `src/robotics-performance-primitives` sparse checkout on the reference build host so
   `prepare_site` can seed pinned node configs):

```bash
python3 -m deployment.render.prepare_site --output sites/<name>/bundle
python3 -m deployment.render.compose --site sites/<name>/site.yaml --output sites/<name>/rendered
```

### 2. Run pre-cutover acceptance and freeze a release bundle

Before moving images to the physical robot host, run the automated acceptance suite and freeze a
SHA-256-verified Release Bundle containing image IDs, SPDX inventories, acceptance evidence, and
an optional Docker image archive:

```bash
python3 -m deployment.release.acceptance --site sites/<name>/site.yaml
python3 -m deployment.release.release_bundle \
  --site sites/<name>/site.yaml \
  --output /path/to/release-bundle \
  --archive-images
```

On the target robot host, verify every checksum and load the archived images without starting any
service:

```bash
python3 -m deployment.release.verify_bundle \
  --bundle /path/to/release-bundle \
  --load-images
```

### 3. Staged bring-up with disarmed start

All real-hardware bring-ups start **disarmed**: camera capture, calibration, TSDF/ESDF geometry,
semantic vision, and operator visualization come online first, while arm controllers remain
inactive, the gripper is not homed, and no motion mode runs until an operator explicitly authorizes
one.

1. Keep the physical robot user-stop within reach. Never use `docker compose down` as an emergency
   stop.
2. Run preflight checks and staged bring-up via `deployment.operate.bringup`:

```bash
python3 -m deployment.operate.bringup \
  --site sites/<name>/site.yaml \
  --profile full \
  --execute
```

3. Verify fresh sensor streams, online AprilTag calibration convergence, robot TF alignment, and
   ESDF obstacle clearance in RViz while stationary and disarmed.
4. Follow the supervised cutover checklist in
   `src/robotics-performance-primitives/docs/deployment/real-hardware.md` before activating any
   controller or motion mode.

## Reference guides in the repository

* `docs/deployment/README.md`: Ordered 5-step deployment index.
* `docs/deployment/new-site.md`: Site File and Site Bundle configuration for simulation and real
  hardware.
* `docs/deployment/calibration-tags.md`: AprilTag `tag36h11` IDs 10 and 11 setup instructions and
  printable targets.
* `docs/deployment/pre-cutover.md`: Acceptance checks, Release Bundle freezing, and bundle
  verification.
* `docs/deployment/real-hardware.md`: Disarmed Start bring-up, supervised cutover, and rollback
  procedure.
* `docs/deployment/cli-and-runtime-reference.md`: Complete CLI module index, bring-up stages, and
  container ROS CLI reference.
