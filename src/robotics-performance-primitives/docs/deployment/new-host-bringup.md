# New host bring-up

Use this guide to prepare a fresh Ubuntu 24.04 for physical robot deployment and load
prebuilt container **Image Families** copied from a reference host (`REF`) onto the new host
(`NEW`). No source builds are required on `NEW`.

Before connecting hardware, confirm that `NEW` meets all
[real-hardware host requirements](../getting-started/supported-platform.md#real-hardware-host) and
review the safety rules in [real-hardware bring-up and cutover](real-hardware.md#safety-boundary).

This guide uses two host names and two shell variables:

- `REF` is the reference host that holds the built or verified container images.
- `NEW` is the workstation you are initializing.
- `$WS` is the partial `robotics-ai-suite` checkout on `NEW` (only `src/robotics-performance-primitives/deployment/` is needed).
- `$RUN` is the **Site** directory on `NEW`.

```bash
WS=$HOME/workspace/robotics-ai-suite
RUN=$HOME/rpp-site
```

## Step 1. Configure Docker, groups, real-time limits, and udev rules

Run these one-time host steps on `NEW` with `sudo`.
These settings live on the host and cannot run inside a container.

### Configure Docker with the containerd image store

Install Docker Engine and Docker Compose v2 from Docker, add your user to the `docker` group, and
enable `containerd-snapshotter` so pinned image IDs stay unchanged across `docker image save` and
`docker image load`:

```bash
sudo usermod -aG docker "$USER"
sudo mkdir -p /etc/docker
sudo python3 - <<'PYEOF'
import json, pathlib
path = pathlib.Path("/etc/docker/daemon.json")
config = json.loads(path.read_text()) if path.exists() else {}
config.setdefault("features", {})["containerd-snapshotter"] = True
path.write_text(json.dumps(config, indent=2) + "\n")
PYEOF
sudo systemctl restart docker
docker info -f '{{.DriverStatus}}'      # must mention io.containerd.snapshotter.v1
docker compose version
```

### Set groups, real-time limits, and udev rules

Create the `realtime` group, add your user to the hardware groups, configure real-time priority
limits, and reload udev:

```bash
sudo groupadd -f realtime
sudo usermod -aG video,render,plugdev,dialout,realtime "$USER"
sudo tee /etc/security/limits.d/99-realtime.conf >/dev/null <<'EOF'
@realtime soft rtprio 99
@realtime hard rtprio 99
@realtime soft memlock unlimited
@realtime hard memlock unlimited
EOF
sudo udevadm control --reload && sudo udevadm trigger
```

Install the RealSense udev rules (`99-realsense-libusb.rules`) into `/etc/udev/rules.d/`.
Log out and back in so the group changes take effect.

Containers receive host groups by numeric GID, and GIDs differ across machines.
Record the numeric IDs on `NEW` for `site.yaml`:

```bash
getent group video render plugdev | cut -d: -f1,3
id -u; id -g
```

If `NEW` has a different CPU count or isolated CPU set than `REF`, update every `cpuset`,
`ros2_control_cpu_affinity`, `cpu_affinity`, and `background_cpu_affinity` value in `site.yaml`
before rendering.

### Configure kernel boot parameters (CPU isolation and IRQ affinity)

Add the kernel parameters from
[real-hardware host requirements](../getting-started/supported-platform.md#real-hardware-host)
to `GRUB_CMDLINE_LINUX_DEFAULT` in `/etc/default/grub`, adjusting the core ranges (`0-11` non-RT,
`12-15` isolated 1 kHz control) to match `NEW`'s CPU topology:

```text
isolcpus=domain,managed_irq,12-15 rcu_nocbs=12-15 irqaffinity=0-11 usbcore.autosuspend=-1 nvme_core.default_ps_max_latency_us=0 pcie_aspm=off
```

`irqaffinity=0-11` keeps default interrupt affinity on the non-RT cores so interrupts spread across
`0-11` instead of landing on isolated control cores `12-15`.

Core ranges are for the reference hardware. Adjust them according to the CPU topology of the new 
host machine if it differs from the reference hardware.

Apply the GRUB update, reboot, and confirm the parameters appear in `/proc/cmdline`:

```bash
sudo update-grub
sudo reboot
# After reboot:
cat /proc/cmdline
```

## Step 2. Check USB cameras and prepare Franka Desk

### Discover camera devices

Run these checks after every host reboot or camera replug.
USB device numbers change across boots, and the Compose renderer requires concrete `/dev/` paths:

```bash
lsusb -d 8086:
v4l2-ctl --list-devices
rs-enumerate-devices --compact
```

- Map the `/dev/bus/usb/<bus>/<dev>` and `/dev/videoN` paths for all connected RealSense cameras
  (four exterior D455 cameras and the wrist D405) under `services.camera-capture.devices` in
  `site.yaml`.
- Do not map USB or video devices into `policy-cameras`.
  That service reads shared-memory frames from `camera-capture` and needs only `accelerators: [gpu]`
  when GPU resize is enabled.
- If your cell uses a non-USB camera pipeline such as GMSL, run your external camera driver and
  republisher separately so it publishes standard `sensor_msgs/Image` and `sensor_msgs/CameraInfo`
  (or `rpp_camera_msgs` shared-memory) topics.

### Prepare Franka Desk

In Franka Desk:

1. Enable FCI.
2. Unlock the brakes.
3. Re-initialize the Franka Hand if it was power-cycled.

The containers never home the gripper on startup (`home_on_start: false`).

## Step 3. Transfer prebuilt images, tooling, and models

Six runtime **Image Families** make up the real-hardware stack (`capture`, `control`, `calibration`,
`perception`, `orchestration`, and `ui`).

For a formal production handover, transfer a signed Release Bundle instead of raw tar archives using
`deployment.release.release_bundle --archive-images` and `deployment.release.verify_bundle --load-images`.
See [pre-cutover acceptance](pre-cutover.md).

### Save and transfer images from REF to NEW

On `REF`, record immutable image IDs, save the archive, and hash it:

```bash
cd ~/rpp-transfer && mkdir -p images
IMAGES="rpp-capture:0.1.0 rpp-control:0.1.0 rpp-calibration:0.1.0 rpp-perception:0.1.0
        rpp-orchestration:0.1.0 rpp-ui:0.1.0"
for image in $IMAGES; do
  docker image inspect "$image" -f "$image {{.Id}}"
done | tee images/ids.txt
docker image save -o images/rpp-runtime-0.1.0.tar $IMAGES
sha256sum images/rpp-runtime-0.1.0.tar > images/SHA256SUMS
```

On `NEW`, copy the archive, verify its checksum, load the images, and confirm every image ID matches:

```bash
rsync -aP REF:rpp-transfer/images/ ~/rpp-transfer/images/
cd ~/rpp-transfer/images && sha256sum -c SHA256SUMS
docker image load -i rpp-runtime-0.1.0.tar
while read -r image id; do
  test "$(docker image inspect "$image" -f '{{.Id}}')" = "$id" && echo "OK  $image" || echo "MISMATCH $image"
done < ids.txt
```

If an ID mismatches, verify that `NEW` uses the containerd image store (Step 1), or record the
loaded image IDs printed on `NEW` under `images:` in `site.yaml`.
Pin immutable image IDs rather than mutable tags in production sites.

### Install deployment tooling and copy semantic models

The `deployment/` tools are plain Python and need only PyYAML on the host (no ROS installation).
Install the host utilities, fetch only `src/robotics-performance-primitives/deployment` with a
partial sparse checkout, and copy the YOLO26 semantic models from `REF` (pass `-L` to dereference
the `yolo26` symlink):

```bash
sudo apt-get install -y python3-yaml x11-xserver-utils xauth rsync
git clone --filter=blob:none --sparse \
  https://github.com/open-edge-platform/robotics-ai-suite.git "$WS"
cd "$WS"
git sparse-checkout set src/robotics-performance-primitives/deployment
cd src/robotics-performance-primitives && git log --oneline -1

mkdir -p "$RUN/models"
rsync -aPL REF:workspace/robotics-ai-suite/src/robotics-performance-primitives/rpp/perception/semantic-vision/models/yolo26/ \
  "$RUN/models/semantic/"
```

<details>
<summary>Summary of files to carry between REF and NEW</summary>

| Item                                                        | Source on REF                                  | Secret                    |
| ----------------------------------------------------------- | ---------------------------------------------- | ------------------------- |
| Image archive and `ids.txt`                                 | `docker image save` (Step 3)                   | No                        |
| `deployment/` tooling                                       | Repository checkout on the target release      | No                        |
| `site.yaml`, `bundle/config`, `bundle/cameras-*`, `dds.xml` | Reference **Site** directory                   | No                        |
| YOLO26 semantic models                                      | `rpp/perception/semantic-vision/models/yolo26` | No                        |
| Xauthority                                                  | Generate locally on `NEW` (Step 4)             | Yes: never copy or commit |

</details>

## Step 4. Generate host GUI credentials

Run these commands from a terminal inside `NEW`'s local graphical desktop session after every login.
They create a scoped X11 cookie at `$RUN/bundle/secrets/xauthority` without running `xhost +`:

```bash
export DISPLAY=:0
XAUTHORITY=${XAUTHORITY:-$(find /run/user/$(id -u) -maxdepth 1 -name '.mutter-Xwaylandauth.*' -print -quit)}
xdpyinfo -display "$DISPLAY" >/dev/null && echo display-ok
install -m 600 /dev/null "$RUN/bundle/secrets/xauthority"
xauth -f "$XAUTHORITY" nlist "$DISPLAY" | sed 's/^..../ffff/' |
  xauth -f "$RUN/bundle/secrets/xauthority" nmerge -
test -s "$RUN/bundle/secrets/xauthority" && echo xauth-ok
```

If RViz logs report `Invalid MIT-MAGIC-COOKIE-1`, repeat this step and recreate `operator-ui`.

## Next steps

With `NEW` prepared and images loaded, continue through the deployment workflow:

1. Mount the table AprilTags with [AprilTag calibration targets](calibration-tags.md).
2. If your cell has custom cameras, CPU masks, or table geometry, review
   [install and configure a site](new-site.md).
3. Configure `site.yaml` and `cameras.yaml`, render the Compose bundle, pass preflight, bring up
   the stack disarmed, and verify readiness with
   [real-hardware bring-up and cutover](real-hardware.md).
