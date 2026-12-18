#!/usr/bin/env bash
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
# ──────────────────────────────────────────────────────────────
# stop_discovery_server.sh
#
# Stops the FastDDS Discovery Server started by
# setup_discovery_server.sh and cleans up the environment.
#
# SOURCE this script (don't execute it) so the env vars are
# unset in the current shell:
#
#   source stop_discovery_server.sh
#
# Author: Javier Felip Leon
# ──────────────────────────────────────────────────────────────

echo "[discovery] Stopping discovery server..."

# Stop the ROS 2 daemon first
ros2 daemon stop 2>/dev/null || true

# Kill discovery server process
if [ -f /tmp/fastdds_discovery_server.pid ]; then
    PID=$(cat /tmp/fastdds_discovery_server.pid)
    if kill -0 "${PID}" 2>/dev/null; then
        kill "${PID}" 2>/dev/null
        echo "[discovery] Killed discovery server (PID=${PID})"
    fi
    rm -f /tmp/fastdds_discovery_server.pid
fi

# Also kill any remaining fastdds discovery processes
pkill -f "fastdds discovery" 2>/dev/null || true

# Clean shared memory
rm -f /dev/shm/sem.fastrtps_* /dev/shm/fastrtps_* /dev/shm/Fast* 2>/dev/null || true

# Unset environment variables
unset ROS_DISCOVERY_SERVER
unset FASTRTPS_DEFAULT_PROFILES_FILE

echo "[discovery] ✅ Discovery server stopped. Environment cleaned."
echo "            Restart ros2 daemon if you want to return to simple discovery:"
echo "            ros2 daemon start"
