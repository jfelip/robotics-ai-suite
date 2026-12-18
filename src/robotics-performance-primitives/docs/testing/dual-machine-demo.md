# Dual-machine simulated demo

Split the simulated demo across two machines to run the simulator on Machine A and the full
control, perception, and orchestration stack on Machine B.

<details>
<summary>Why split across two machines and how transport works</summary>

In a physical robot deployment, the arm and cameras connect to a dedicated control computer that
runs `ros2_control`, perception, and orchestration.
Running the simulator and the full RPP stack on one workstation mixes physics and multi-camera
Vulkan rendering with 1 kHz differential IK and OpenVINO perception, and tests only local shared
memory.

The dual-machine demo matches the physical deployment boundary:

- **Machine A (simulated robot and cameras).** Runs only `sim-scene` (MuJoCo 4 physics, `/clock`,
  `/physics_sim/panda_umi/{arm,gripper}/joint_states`, and five SAPIEN RGB-D cameras).
  It stands in for the physical Franka arm, gripper, and RealSense cameras.
- **Machine B (robot-control host).** Runs `robot-hardware` (`ros2_control`,
  `robot_state_publisher`, and `sim_gripper_bridge`) along with `env-colliders`,
  `online-calibration`, `scene-geometry`, `semantic-perception`, `constraint-control`,
  `action-executor`, `mode-manager`, and `manipulation`.
  It matches a real robot host, using `physics_sim/TopicBasedHardwareInterface` instead of
  `franka_hardware`.

Shared memory does not cross hosts, and raw RGB-D streams saturate a 1 GbE link.
The dual-machine scripts switch the camera pipeline to `--transport compressed` over unicast
CycloneDDS peering.
Compressed mode sends JPEG RGB on `/color/image_raw/compressed` and raw depth by default.
To compress depth as well, enable `--compress-depth true` on Machine A and
`--depth-compression rvl` on Machine B.
See [measured bandwidth and compute](../development/image-transport.md#measured-bandwidth-and-compute)
for bandwidth and CPU figures.

</details>

## Prerequisites

Prepare both hosts before bringing up the split stack:

- **Network.** Two Ubuntu 24.04 hosts on a wired Ethernet subnet (1 GbE or faster) sharing a
  `ROS_DOMAIN_ID` (default `47`).
- **Machine A (simulator workstation).** A host with a Vulkan-ready GPU where `./scripts/rpp_setup.py`
  has generated `sites/sim-manipulation/rendered/` and built `rpp-simulation`.
  Build `rpp-ui` as well if you plan to open the RViz operator panel on Machine A.
- **Machine B (robot-control host).** An Intel `x86_64` host with an Intel GPU (such as an Intel
  Core Ultra system with iGPU) for OpenVINO perception and VLA inference, where the native workspace
  is installed and configured.

## Install and configure Machine B

Install the native demo on Machine B at the same commit or branch as Machine A.
Follow the [ROS workspace guide](../development/ros-workspace.md),
[running the simulated demo natively](../development/ros-workspace.md#6-run-the-simulated-demo-natively),
and the [host accelerators guide](../development/host-accelerators.md) for OS prerequisites and
Intel GPU and NPU setup.

Then complete two dual-machine steps:

1. After running `./scripts/rpp_setup.py` on Machine A, copy the rendered site bundle from
   Machine A into `~/rpp-ws/site/` on Machine B:

   ```bash
   # Run from Machine A:
   rsync -a sites/sim-manipulation/ <user>@<machine-b-ip>:~/rpp-ws/site/
   ```

2. Point CycloneDDS at the wired interface by creating `~/rpp-ws/cyclonedds.xml` and
   `~/rpp-ws/rpp-dds.env` on Machine B with Machine B's wired interface name, Machine A's IP
   address, and the shared `ROS_DOMAIN_ID` (default `47`):

   ```xml
   <!-- ~/rpp-ws/cyclonedds.xml -->
   <CycloneDDS xmlns="https://cdds.io/config">
     <Domain id="any">
       <General>
         <Interfaces>
           <NetworkInterface name="<machine-b-nic>" priority="default" multicast="false" />
         </Interfaces>
         <AllowMulticast>false</AllowMulticast>
       </General>
       <Discovery>
         <Peers>
           <Peer address="127.0.0.1" />
           <Peer address="<machine-a-ip>" />
         </Peers>
         <ParticipantIndex>auto</ParticipantIndex>
         <MaxAutoParticipantIndex>200</MaxAutoParticipantIndex>
       </Discovery>
     </Domain>
   </CycloneDDS>
   ```

   ```bash
   # ~/rpp-ws/rpp-dds.env
   export ROS_DOMAIN_ID=47
   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
   export CYCLONEDDS_URI="file://${HOME}/rpp-ws/cyclonedds.xml"
   ```

## Bring up the dual-machine demo

1. On Machine A, start the simulated robot and camera generator.
   Point `--peer` at Machine B's wired IP address and `--interface` at Machine A's wired NIC.
   Add `--viewer` to open the SAPIEN desktop window on Machine A.
   To use PyBullet instead of the default MuJoCo 4 backend, add `--sim-engine pybullet`:

   ```bash
   ./scripts/rpp_sim_host.sh --peer <machine-b-ip> --interface <machine-a-nic> --domain 47 --viewer
   ```

2. On Machine B, start `robot-hardware` (`ros2_control`) and the full control, perception, and
   orchestration stack in `--sim-host` mode.
   This mode skips local `sim-scene` and switches camera inputs to `compressed`.
   If Machine B has no desktop display, pass `--no-ui`:

   ```bash
   python3 ~/rpp-ws/src/robotics-performance-primitives/scripts/rpp_host_demo.py up \
     --sim-host --no-ui --site ~/rpp-ws/site --workspace ~/rpp-ws
   ```

   Wait for `rpp_host_demo.py` to start `robot-hardware`, connect to Machine A's `/clock` and
   simulated joint topics, confirm that the arm controller is active, and report that ESDF,
   semantic tracks, and the manipulation coordinator are ready.

3. If you want to open the RViz **Manipulation** panel on Machine A or on a third operator desktop
   on the same subnet, run `rpp_operator_panel.sh`.
   Pass `--compressed-cameras` so RViz subscribes to Machine A's compressed RGB streams:

   ```bash
   ./scripts/rpp_operator_panel.sh --host <machine-b-ip> --domain 47 --compressed-cameras
   ```

   If Machine B has a desktop display and you omitted `--no-ui` in step 2, RViz opens on Machine B
   instead.

4. When you finish, stop the dual-machine demo in reverse order:

   ```bash
   # On Machine B:
   python3 ~/rpp-ws/src/robotics-performance-primitives/scripts/rpp_host_demo.py down

   # On Machine A:
   docker rm -f rpp-operator-panel 2>/dev/null || true
   ./scripts/rpp_sim_host.sh --stop
   ```

## Related guides

- [Simulated demo](simulated-demo.md): turnkey single-host Docker demo and RViz walkthrough.
- [Integration tests](integration-tests.md): automated live simulation suite using `--target split`.
- [Image transport](../development/image-transport.md): `shm`, `image`, and `compressed` camera
  transport details.
