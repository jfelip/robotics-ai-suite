#!/usr/bin/env bash
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
# ──────────────────────────────────────────────────────────────
# setup_discovery_server.sh
#
# Starts a FastDDS Discovery Server and configures the current
# shell so that every ROS 2 node / CLI tool uses it for DDS
# discovery instead of the default multicast-based protocol.
#
# SOURCE this script in every terminal BEFORE launching ROS 2
# nodes or using ros2 CLI tools:
#
#   source $(ros2 pkg prefix generic_robot_description)/share/\
#          generic_robot_description/scripts/setup_discovery_server.sh
#
# Or more conveniently from the workspace:
#
#   source ~/pm-cobots-ws/install/setup.bash
#   source ~/pm-cobots-ws/install/generic_robot_description/share/\
#          generic_robot_description/scripts/setup_discovery_server.sh
#
# The script is idempotent: sourcing it multiple times will not
# start additional discovery servers — it detects if one is already
# running and just exports the environment variables.
#
# To stop the discovery server:
#   source stop_discovery_server.sh
#   (located in the same directory)
#
# Author: Javier Felip Leon
# ──────────────────────────────────────────────────────────────

set -e

DISCOVERY_PORT="${DISCOVERY_PORT:-11811}"
DISCOVERY_SERVER_ID="${DISCOVERY_SERVER_ID:-0}"
DISCOVERY_ADDRESS="127.0.0.1"

# Resolve the directory where this script lives
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Path to the Super Client XML profile (for CLI introspection tools)
SUPER_CLIENT_XML="${SCRIPT_DIR}/../config/fastdds_discovery_super_client.xml"

# ── Stop the ROS 2 daemon (it caches DDS participants from simple discovery) ──
echo "[discovery] Stopping ros2 daemon (stale simple-discovery cache)..."
ros2 daemon stop 2>/dev/null || true

# ── Clean stale FastRTPS shared-memory segments ──
echo "[discovery] Cleaning stale FastRTPS shared memory..."
rm -f /dev/shm/sem.fastrtps_* /dev/shm/fastrtps_* /dev/shm/Fast* 2>/dev/null || true

# ── Start discovery server if not already running ──
if pgrep -f "fastdds discovery.*-i ${DISCOVERY_SERVER_ID}" > /dev/null 2>&1; then
    echo "[discovery] Discovery server already running (id=${DISCOVERY_SERVER_ID}, port=${DISCOVERY_PORT})"
else
    echo "[discovery] Starting FastDDS Discovery Server (id=${DISCOVERY_SERVER_ID}, port=${DISCOVERY_PORT})..."
    fastdds discovery \
        -i "${DISCOVERY_SERVER_ID}" \
        -p "${DISCOVERY_PORT}" \
        -l "${DISCOVERY_ADDRESS}" \
        > /tmp/fastdds_discovery_server.log 2>&1 &
    DISCOVERY_PID=$!

    # Brief wait to check it started successfully
    sleep 0.5
    if kill -0 "${DISCOVERY_PID}" 2>/dev/null; then
        echo "[discovery] Discovery server started (PID=${DISCOVERY_PID})"
        echo "${DISCOVERY_PID}" > /tmp/fastdds_discovery_server.pid
    else
        echo "[discovery] ERROR: Discovery server failed to start. Check /tmp/fastdds_discovery_server.log"
        if [[ "${BASH_SOURCE[0]}" != "${0}" ]]; then
            return 1
        else
            exit 1
        fi
    fi
fi

# ── Export environment variables ──
export ROS_DISCOVERY_SERVER="${DISCOVERY_ADDRESS}:${DISCOVERY_PORT}"
echo "[discovery] ROS_DISCOVERY_SERVER=${ROS_DISCOVERY_SERVER}"

# Super Client profile for CLI tools
if [ -f "${SUPER_CLIENT_XML}" ]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="${SUPER_CLIENT_XML}"
    echo "[discovery] FASTRTPS_DEFAULT_PROFILES_FILE=${SUPER_CLIENT_XML}"
else
    echo "[discovery] WARNING: Super Client XML not found at ${SUPER_CLIENT_XML}"
    echo "[discovery]   ros2 topic list / ros2 node list may not show all entries."
fi

# ── Restart daemon with discovery server awareness ──
echo "[discovery] Starting ros2 daemon with discovery server..."
ros2 daemon start 2>/dev/null || true

echo ""
echo "[discovery] ✅ Ready. All ROS 2 nodes launched from this shell will use the"
echo "            discovery server at ${DISCOVERY_ADDRESS}:${DISCOVERY_PORT}."
echo ""
echo "    Remember to source this script in EVERY terminal that runs ROS 2 nodes."
echo ""

set +e
