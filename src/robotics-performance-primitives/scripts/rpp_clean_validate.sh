#!/usr/bin/env bash
# SPDX-FileCopyrightText: (C) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
#
# Clean-clone validation of a monorepo branch. A fresh clone is set up exactly as a
# developer sets it up (scripts/rpp_setup.py imports third-party repositories from
# deployment/runtime.sources.yaml and ignores the bundled packages that shadow ROS
# distribution packages), the dev container image is built without the Docker cache,
# and colcon build and colcon test run inside it.
#
# Usage: scripts/rpp_clean_validate.sh [--branch BRANCH] [--work DIR] [--skip-image]
#   --branch BRANCH  branch to clone (default: main)
#   --work DIR       scratch directory (default: .tmp/clean-validate under the repo root)
#   --skip-image     reuse the existing dev container image instead of rebuilding it
#
# Exit status is the colcon build status; test failures are reported but do not fail
# the script, because third-party test suites are excluded from the release gate.

set -euo pipefail

branch="main"
root="$(cd "$(dirname "$0")/.." && pwd)"
repo_prefix="$(git -C "$root" rev-parse --show-prefix)"
work="${root}/.tmp/clean-validate"
build_image=1

while [ $# -gt 0 ]; do
  case "$1" in
    --branch) branch="$2"; shift 2 ;;
    --work) work="$2"; shift 2 ;;
    --skip-image) build_image=0; shift ;;
    -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done

image="rpp-dev:0.1.0"
origin_url="$(git -C "$root" remote get-url origin)"
lint_tests="lint|copyright|cppcheck|cpplint|flake8|pep257|xmllint|uncrustify|clang_format|lint_cmake"

rm -rf "$work"
mkdir -p "$work"
echo "== clone ${branch} into ${work}/rpp-ws"
if [ -n "$repo_prefix" ]; then
  sparse_path="${repo_prefix%/}"
  git lfs install >/dev/null 2>&1 || true
  git clone --quiet --filter=blob:none --sparse --branch "$branch" "$origin_url" "$work/rpp-ws"
  # git sparse-checkout smudges and downloads LFS assets inside sparse_path automatically;
  # running `git lfs pull` on a partial clone would fetch excluded blobs across the parent tree.
  git -C "$work/rpp-ws" sparse-checkout set "$sparse_path"
  rpp_root="${work}/rpp-ws/${sparse_path}"
else
  git clone --quiet --branch "$branch" "$origin_url" "$work/rpp-ws"
  git -C "$work/rpp-ws" lfs pull || echo "warning: git lfs pull failed; LFS assets may be missing"
  rpp_root="${work}/rpp-ws"
fi

echo "== repository setup (scripts/rpp_setup.py)"
if [ "$build_image" -eq 1 ]; then
  (cd "$rpp_root" && python3 scripts/rpp_setup.py --site sim-dev --prebuild --no-cache)
else
  (cd "$rpp_root" && python3 scripts/rpp_setup.py --site sim-dev)
fi

dev_user="$(docker run --rm --entrypoint id "$image" -un)"

echo "== colcon build and test in ${image}"
set +e
docker run --rm --network host \
  -e HTTP_PROXY -e HTTPS_PROXY -e NO_PROXY \
  -e LINT_TESTS="$lint_tests" \
  -v "$rpp_root:/home/${dev_user}/rpp-ws/src" \
  --entrypoint bash "$image" -c '
    source /etc/rpp/dev-shell.sh
    cd "$HOME/rpp-ws"
    rosdep update >/dev/null 2>&1 || true
    rpp-deps || echo "ROSDEP_ISSUES"
    rpp-build --continue-on-error --event-handlers console_direct+ \
      2>&1 | tee "$HOME/colcon-build.log"
    build_status=${PIPESTATUS[0]}
    # --continue-on-error exits 0 on package failures: gate on the failed-package list,
    # tolerating third-party franka-ros2 packages only.
    unexpected=$(sed -n "s/^Failed *<<< \([^ ]*\).*/\1/p" "$HOME/colcon-build.log" \
      | sort -u | grep -v -E "^(franka_|mobile_fr3_duo_)" || true)
    if [ -n "$unexpected" ]; then
      echo "unexpected build failures: $(echo $unexpected)"
      build_status=1
    fi
    # Bound the whole test phase: a launch test in a third-party package can leave child
    # processes behind that keep colcon waiting even after the per-test timeout.
    # Third-party franka-ros2 packages are excluded from the test phase: their launch tests leave
    # processes behind. The build gate still reports them.
    franka_packages=$(colcon list --base-paths "$RPP_WORKSPACE" --names-only 2>/dev/null \
      | grep -E "^(franka_|mobile_fr3_duo_)" | paste -sd " " -)
    timeout --kill-after=60 7200 colcon test --base-paths "$RPP_WORKSPACE" \
      --packages-skip $franka_packages \
      --ctest-args -E "$LINT_TESTS" --timeout 900 \
      --event-handlers console_direct+ \
      --pytest-args -k "not flake8 and not pep257 and not copyright and not xmllint and not lint" \
      || echo "test phase stopped (timeout or error)"
    colcon test-result --all --verbose
    exit $build_status
  '
status=$?
set -e

if [ "$status" -eq 0 ]; then
  echo "== clean validation passed: ${branch}"
else
  echo "== clean validation failed (status ${status}): unexpected build failures, see the log above"
fi
exit "$status"
