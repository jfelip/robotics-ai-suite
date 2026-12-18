#!/usr/bin/env bash
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/rpp/setup.bash
exec /opt/pi05/bin/python /opt/rpp/lib/fr3_vla/pi05_leader_runtime "$@"
