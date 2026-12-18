#!/usr/bin/env bash
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
#
# Generate the YOLO26 OpenVINO runtime models for a site. Runs the semantic-vision
# generators in the dev image, so the host needs only Docker. The checkpoints are AGPL-3.0;
# pass --accept-model-license=AGPL-3.0 to acknowledge that before any download.
#
#   deployment/scripts/generate_semantic_models.sh --accept-model-license=AGPL-3.0 \
#       --output site/models/semantic
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
IMAGE="${RPP_DEV_IMAGE:-rpp-dev:0.1.0}"
SOURCE="$ROOT/rpp/perception/semantic-vision"
OUTPUT=""
LICENSE_ACK=""
while (($#)); do
  case "$1" in
    --accept-model-license=*) LICENSE_ACK="${1#*=}" ;;
    --output=*) OUTPUT="${1#*=}" ;;
    --output)
      [[ $# -ge 2 ]] || { echo "--output needs a directory." >&2; exit 64; }
      OUTPUT="$2"; shift ;;
    *) echo "Usage: $0 --accept-model-license=AGPL-3.0 --output DIR" >&2; exit 64 ;;
  esac
  shift
done
[[ "$LICENSE_ACK" == "AGPL-3.0" ]] || { echo "Pass --accept-model-license=AGPL-3.0 to generate the YOLO26 models." >&2; exit 64; }
[[ -n "$OUTPUT" ]] || { echo "Pass --output DIR (for example site/models/semantic)." >&2; exit 64; }
[[ -f "$SOURCE/models/yolo26_sources.lock.json" ]] || { echo "Import the repos first: rpp/perception/semantic-vision is missing." >&2; exit 1; }
OUTPUT="$(mkdir -p "$OUTPUT" && cd "$OUTPUT" && pwd)"

docker run --rm --network host --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -e RPP_ACCEPT_YOLO26_LICENSE="$LICENSE_ACK" \
  -e HTTP_PROXY="${HTTP_PROXY:-}" -e HTTPS_PROXY="${HTTPS_PROXY:-}" -e NO_PROXY="${NO_PROXY:-}" \
  -v "$SOURCE:/src:ro" -v "$OUTPUT:/out" -v "$ROOT/deployment/scripts/yolo26_generate.sh:/generate.sh:ro" \
  --entrypoint bash "$IMAGE" /generate.sh

# The runtime reads models_dir as the tree root, so move the generated yolo26/ contents up.
if [[ -d "$OUTPUT/yolo26" ]]; then
  mv "$OUTPUT/yolo26"/* "$OUTPUT/" && rmdir "$OUTPUT/yolo26"
fi
echo "YOLO26 runtime models in $OUTPUT"
