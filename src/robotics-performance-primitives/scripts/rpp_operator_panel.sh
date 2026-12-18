#!/usr/bin/env bash
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
#
# Start the operator panel on this machine, against the native demo running on another host.
# The panel is the operator-ui service of the rpp-ui image, started the way compose starts it:
# the image's entrypoint runs the service from /etc/rpp/runtime.json. The image carries the RViz
# plugin and the robot description under /opt/rpp.
#
#   scripts/rpp_operator_panel.sh --host <user>@<demo-host> [--domain 47] [--site <site dir>] [--compressed-cameras]

set -euo pipefail

host="${RPP_DEMO_HOST:-}"
domain=47
site="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/sites/sim-manipulation"
image="rpp-ui:0.1.0"
name="rpp-operator-panel"
compressed_cameras=0

while [[ "$#" -gt 0 ]]; do
    case "$1" in
        --host) host="$2"; shift 2 ;;
        --domain) domain="$2"; shift 2 ;;
        --site) site="$2"; shift 2 ;;
        --compressed-cameras) compressed_cameras=1; shift ;;
        -h|--help)
            sed -n '3,9p' "$0"; exit 0 ;;
        *) echo "Unknown argument: $1" >&2; exit 2 ;;
    esac
done

if [[ -z "${host}" ]]; then
    echo "Missing --host <user>@<demo-host> (or RPP_DEMO_HOST)." >&2
    exit 2
fi

peer_host="${host#*@}"
rendered="${site}/rendered/runtime.json"
state="${HOME}/.cache/rpp-operator-panel"

if [[ -z "${DISPLAY:-}" ]]; then
    echo "DISPLAY is not set: the panel needs this desktop's X server." >&2
    exit 1
fi
if [[ ! -f "${rendered}" ]]; then
    echo "Missing ${rendered}: render the site first." >&2
    exit 1
fi
xauth="${XAUTHORITY:-${HOME}/.Xauthority}"
command -v docker >/dev/null || { echo "docker is required" >&2; exit 1; }

mkdir -p "${state}"

# The site's runtime, with this host's DDS domain, discovery range and display.
python3 - "${rendered}" "${state}/runtime.json" "${domain}" "${DISPLAY}" <<'PY'
import json, sys
src, dst, domain, display = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
runtime = json.load(open(src))
runtime["environment"].update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE="SUBNET")
runtime["services"]["operator-ui"].setdefault("environment", {})["DISPLAY"] = display
json.dump(runtime, open(dst, "w"), indent=2)
PY

# Unicast peering with the demo host: multicast over the wireless link loses the image frames.
cat > "${state}/cyclonedds.xml" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces>
        <NetworkInterface autodetermine="true" />
      </Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <Peers>
        <Peer address="127.0.0.1" />
        <Peer address="${peer_host}" />
      </Peers>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>200</MaxAutoParticipantIndex>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF

extra_mounts=()
if [[ "${compressed_cameras}" -eq 1 ]]; then
    # In ROS 2 Jazzy, rviz_default_plugins/Image selects compressed transport from the /compressed
    # topic suffix rather than the YAML Transport Hint property.
    python3 - "${site}/bundle/config/ui/manipulation.rviz" "${state}/manipulation.rviz" <<'PY'
import sys, yaml
src, dst = sys.argv[1], sys.argv[2]
doc = yaml.safe_load(open(src))
for display in doc["Visualization Manager"]["Displays"]:
    if display.get("Name") == "Cameras":
        for cam in display.get("Displays", []):
            topic = cam.get("Topic", {}).get("Value", "")
            if topic.endswith("/image_raw"):
                cam["Topic"]["Value"] = f"{topic}/compressed"
yaml.safe_dump(doc, open(dst, "w"), sort_keys=False)
PY
    extra_mounts+=(-v "${state}/manipulation.rviz:/etc/rpp/config/ui/manipulation.rviz:ro")
fi

docker rm -f "${name}" >/dev/null 2>&1 || true
docker run -d --name "${name}" --network host --ipc host \
    --device /dev/dri/renderD128 --device /dev/dri/card1 \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v "${state}/runtime.json:/etc/rpp/runtime.json:ro" \
    -v "${site}/bundle/config:/etc/rpp/config:ro" \
    "${extra_mounts[@]}" \
    -v "${state}/cyclonedds.xml:/etc/rpp/dds.xml:ro" \
    -v "${xauth}:/run/rpp/xauthority:ro" \
    "${image}" operator-ui >/dev/null

echo "[rpp-panel] started ${name}: domain ${domain}, peer ${peer_host}"
echo "[rpp-panel] logs: docker logs -f ${name}; stop: docker rm -f ${name}"
