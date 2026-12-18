#!/usr/bin/env bash
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
#
# Run the simulator (physics world, /clock, and 5 RGB-D cameras) on this machine. The rest of
# the stack — including simulated ros2_control (robot-hardware), perception, IK, and orchestration
# — runs on the demo host with scripts/rpp_host_demo.py --sim-host. The physics runs headless by
# default, so the GPU is left to rendering. --viewer opens the simulator viewer, the render
# engine's window with orbit camera, Ctrl+drag forces, contacts and collision meshes. --debug-gui
# opens the physics engine debug window (PyBullet or MuJoCo).
#
#   scripts/rpp_sim_host.sh --peer <demo host address> [--interface enp45s0] [--domain 47] [--site <site dir>] [--scene <scene>] [--sim-engine pybullet|mujoco] [--transport compressed|image|shm] [--compress-depth true|false] [--viewer] [--debug-gui] [--stop]
#
# --scene selects the simulation scene: a file of the site bundle's config/scene, or the name of a
# panda_umi_description scene in the image (cube_pick_and_place). The demo host takes the same
# --scene, for its static colliders. The default is the site's scene.
#
# RPP_SIM_EXTRA_COMPOSE=<file> adds one more compose file, for development overrides such as
# a renderer module mounted from the repository.
#
# The service is the rendered sim-scene service of the site, using the site's iGPU render node
# and the ROS domain and DDS peers of the demo host. With --viewer or --debug-gui it also gets
# this host's display.

set -euo pipefail

peer=""
iface="enp45s0"
domain=47
site="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/sites/sim-manipulation"
stop=0
viewer=0
debug_gui=0
scene=""
sim_engine="mujoco"
transport="compressed"
compress_depth="false"

while [[ "$#" -gt 0 ]]; do
    case "$1" in
        --peer) peer="$2"; shift 2 ;;
        --interface) iface="$2"; shift 2 ;;
        --domain) domain="$2"; shift 2 ;;
        --site) site="$2"; shift 2 ;;
        --stop) stop=1; shift ;;
        --viewer) viewer=1; shift ;;
        --debug-gui) debug_gui=1; shift ;;
        --scene) scene="$2"; shift 2 ;;
        --sim-engine) sim_engine="$2"; shift 2 ;;
        --transport) transport="$2"; shift 2 ;;
        --compress-depth) compress_depth="$2"; shift 2 ;;
        -h|--help) sed -n '5,17p' "$0"; exit 0 ;;
        *) echo "Unknown argument: $1" >&2; exit 2 ;;
    esac
done

case "${sim_engine}" in
    ""|pybullet|mujoco) ;;
    *) echo "Invalid --sim-engine '${sim_engine}': expected pybullet or mujoco." >&2; exit 2 ;;
esac
case "${transport}" in
    shm|image|compressed) ;;
    *) echo "Invalid --transport '${transport}': expected shm, image, or compressed." >&2; exit 2 ;;
esac
case "${compress_depth}" in
    true|false) ;;
    *) echo "Invalid --compress-depth '${compress_depth}': expected true or false." >&2; exit 2 ;;
esac

rendered="${site}/rendered"
state="${HOME}/.cache/rpp-sim-host"
extra=()
if [[ -n "${RPP_SIM_EXTRA_COMPOSE:-}" ]]; then
    extra=(-f "${RPP_SIM_EXTRA_COMPOSE}")
fi
compose=(docker compose -p rpp-sim-host -f "${rendered}/compose.yaml" -f "${state}/compose.override.yaml" "${extra[@]}")

if [[ "${stop}" -eq 1 ]]; then
    [[ -f "${state}/compose.override.yaml" ]] && "${compose[@]}" rm -sf sim-scene >/dev/null 2>&1 || true
    echo "[rpp-sim-host] simulator stopped"
    exit 0
fi

if [[ -z "${peer}" ]]; then
    echo "--peer is required: the demo host's address on ${iface}." >&2
    exit 2
fi
window=$(( viewer || debug_gui ))
if [[ "${window}" -eq 1 && -z "${DISPLAY:-}" ]]; then
    echo "DISPLAY is not set: the simulator windows need this desktop's X server." >&2
    exit 1
fi
if [[ ! -f "${rendered}/runtime.json" || ! -f "${rendered}/compose.yaml" ]]; then
    echo "Missing ${rendered}: render the site first." >&2
    exit 1
fi
xauth="${XAUTHORITY:-${HOME}/.Xauthority}"
mkdir -p "${state}"

# The scene path inside the container: the bundle's copy, else the installed package config.
scene_arg=""
if [[ -n "${scene}" ]]; then
    case "${scene}" in
        */*) scene_arg="${scene}" ;;
        *)
            file="${scene%.yaml}"
            [[ "${file}" == *_scene ]] || file="${file}_scene"
            if [[ -f "${site}/bundle/config/scene/${file}.yaml" ]]; then
                scene_arg="/etc/rpp/config/scene/${file}.yaml"
            else
                scene_arg="/opt/rpp/share/panda_umi_description/config/${file}.yaml"
            fi ;;
    esac
fi

# The site's runtime with this host's ROS domain, discovery range, camera transport, and viewer.
python3 - "${rendered}/runtime.json" "${state}/runtime.json" "${domain}" "${viewer}" "${debug_gui}" "${scene_arg}" "${transport}" "${compress_depth}" "${sim_engine}" <<'PY'
import json, sys
src, dst, domain, viewer, debug_gui, scene, transport, compress_depth, sim_engine = sys.argv[1:10]
runtime = json.load(open(src))
runtime["environment"].update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE="SUBNET")
overrides = {
    "show_gui": str(viewer == "1").lower(),
    "debug_gui": str(debug_gui == "1").lower(),
    "camera_transport": transport,
    "compress_depth": compress_depth,
    "depth_format": "rvl",
}
if sim_engine:
    overrides["sim_engine"] = sim_engine
drop = set(overrides) | {"publish_compressed", "control_start_delay"}
argv = [arg for arg in runtime["services"]["sim-scene"]["argv"]
        if arg.split(":=", 1)[0] not in drop]
argv += [f"{name}:={value}" for name, value in overrides.items()]
if scene:
    argv = [f"scene:={scene}" if arg.startswith("scene:=") else arg for arg in argv]
runtime["services"]["sim-scene"]["argv"] = argv
json.dump(runtime, open(dst, "w"), indent=2)
PY

# DDS runs only on the wired interface, with unicast discovery to the demo host and to this
# host's own address for the simulator's nodes.
local_addr="$(ip -4 -o addr show dev "${iface}" | awk '{split($4, a, "/"); print a[1]; exit}')"
if [[ -z "${local_addr}" ]]; then
    echo "Interface ${iface} has no IPv4 address." >&2
    exit 1
fi
cat > "${state}/cyclonedds.xml" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="${iface}" />
      </Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Internal>
      <SocketReceiveBufferSize min="4MB" />
      <SocketSendBufferSize min="4MB" />
      <!-- A reliable writer blocks once its unacknowledged data passes WhcHigh
           (500 kB by default, less than one camera image). -->
      <Watermarks>
        <WhcHigh>32MB</WhcHigh>
        <WhcHighInit>8MB</WhcHighInit>
        <WhcAdaptive>false</WhcAdaptive>
      </Watermarks>
    </Internal>
    <Discovery>
      <Peers>
        <Peer address="${local_addr}" />
        <Peer address="${peer}" />
      </Peers>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>200</MaxAutoParticipantIndex>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF

if [[ "${window}" -eq 1 ]]; then
    display_env="    environment:
      DISPLAY: \"${DISPLAY}\"
      XAUTHORITY: /run/rpp/xauthority
"
    display_volumes="      - /tmp/.X11-unix:/tmp/.X11-unix
      - ${xauth}:/run/rpp/xauthority:ro"
else
    display_env=""
    display_volumes=""
fi
cat > "${state}/compose.override.yaml" <<EOF
services:
  sim-scene:
${display_env}    volumes:
      - ${state}/runtime.json:/etc/rpp/runtime.json:ro
      - ${state}/cyclonedds.xml:/etc/rpp/dds.xml:ro
${display_volumes}
EOF

"${compose[@]}" up -d --force-recreate sim-scene
if [[ "${window}" -eq 1 ]]; then
    echo "[rpp-sim-host] simulator started on domain ${domain} with its windows (transport=${transport}, compress_depth=${compress_depth}); DDS on ${iface}, peer ${peer}"
else
    echo "[rpp-sim-host] simulator started headless on domain ${domain} (transport=${transport}, compress_depth=${compress_depth}); DDS on ${iface}, peer ${peer}"
fi
echo "[rpp-sim-host] logs: docker compose -p rpp-sim-host logs -f sim-scene; stop: $0 --stop"
