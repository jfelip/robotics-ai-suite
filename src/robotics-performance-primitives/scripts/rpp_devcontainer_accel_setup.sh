#!/usr/bin/env bash
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail

quiet=false
for arg in "$@"; do
    case "${arg}" in
        --quiet)
            quiet=true
            ;;
        *)
            echo "Unknown argument: ${arg}" >&2
            exit 1
            ;;
    esac
done

log() {
    if [ "${quiet}" = false ]; then
        echo "[RPP] $*"
    fi
}

if command -v sudo >/dev/null 2>&1; then
    SUDO='sudo -E'
else
    SUDO=''
fi

${SUDO} tee /etc/profile.d/rpp_openvino_npu.sh >/dev/null <<'EOF'
export ZE_ENABLE_ALT_DRIVERS=libze_intel_gpu.so.1,libze_intel_npu.so
EOF

${SUDO} mkdir -p /etc/environment.d
${SUDO} tee /etc/environment.d/rpp-openvino-npu.conf >/dev/null <<'EOF'
ZE_ENABLE_ALT_DRIVERS=libze_intel_gpu.so.1,libze_intel_npu.so
EOF

target_user="${USER:-}"
if [ -z "${target_user}" ]; then
    target_user="$(id -un)"
fi

ensure_group_for_gid() {
    local gid="$1"
    local group_name

    if [ -z "${gid}" ] || ! [[ "${gid}" =~ ^[0-9]+$ ]]; then
        return 0
    fi

    group_name="$(getent group "${gid}" | cut -d: -f1 || true)"
    if [ -z "${group_name}" ]; then
        group_name="rpp_device_${gid}"
        ${SUDO} groupadd --gid "${gid}" "${group_name}"
    fi

    if id -nG "${target_user}" | tr ' ' '\n' | grep -qx "${group_name}"; then
        return 0
    fi

    ${SUDO} usermod -aG "${group_name}" "${target_user}"
}

ensure_named_group_gid() {
    local group_name="$1"
    local gid="$2"
    local existing_name
    local current_gid
    local old_group_name

    if [ -z "${gid}" ] || ! [[ "${gid}" =~ ^[0-9]+$ ]]; then
        getent group "${group_name}" >/dev/null || ${SUDO} groupadd "${group_name}"
        return 0
    fi

    existing_name="$(getent group "${gid}" | cut -d: -f1 || true)"
    if [ "${existing_name}" = "${group_name}" ]; then
        :
    elif [ -n "${existing_name}" ]; then
        if getent group "${group_name}" >/dev/null; then
            current_gid="$(getent group "${group_name}" | cut -d: -f3)"
            old_group_name="${group_name}_old_${current_gid}"
            if ! getent group "${old_group_name}" >/dev/null; then
                ${SUDO} groupmod --new-name "${old_group_name}" "${group_name}"
            fi
        fi
        ${SUDO} groupmod --new-name "${group_name}" "${existing_name}"
    elif getent group "${group_name}" >/dev/null; then
        current_gid="$(getent group "${group_name}" | cut -d: -f3)"
        if [ "${current_gid}" != "${gid}" ]; then
            ${SUDO} groupmod --gid "${gid}" "${group_name}"
        fi
    else
        ${SUDO} groupadd --gid "${gid}" "${group_name}"
    fi

    ${SUDO} usermod -aG "${group_name}" "${target_user}"
}

grant_device_access() {
    local path="$1"
    local gid

    if [ ! -e "${path}" ]; then
        return 0
    fi

    gid="$(stat -c '%g' "${path}")"
    ensure_group_for_gid "${gid}"

    if command -v setfacl >/dev/null 2>&1; then
        ${SUDO} setfacl -m "u:${target_user}:rw" "${path}" || true
    fi
}

accel_gid=""
dri_gid=""

if [ -e /dev/accel/accel0 ]; then
    accel_gid="$(stat -c '%g' /dev/accel/accel0)"
    grant_device_access /dev/accel/accel0
fi

shopt -s nullglob
for render_node in /dev/dri/renderD*; do
    if [ -z "${dri_gid}" ]; then
        dri_gid="$(stat -c '%g' "${render_node}")"
        ensure_named_group_gid render "${dri_gid}"
    fi
    grant_device_access "${render_node}"
done
shopt -u nullglob

${SUDO} tee /etc/profile.d/rpp_accel_gids.sh >/dev/null <<EOF
export ACCEL_GID="${accel_gid}"
export DRI_GID="${dri_gid}"
export RPP_DEVICE_GID="${accel_gid:-${dri_gid}}"
export RPP_ACCEL_GID="${accel_gid}"
export RPP_DRI_GID="${dri_gid}"
export ZE_ENABLE_ALT_DRIVERS="libze_intel_gpu.so.1,libze_intel_npu.so"
EOF

# apt does not read the proxy variables; the container's `sudo apt-get` needs the proxy written to apt.
if [ -n "${HTTP_PROXY:-}${HTTPS_PROXY:-}" ]; then
    printf 'Acquire::http::Proxy "%s";\nAcquire::https::Proxy "%s";\n' "${HTTP_PROXY:-}" "${HTTPS_PROXY:-}" \
        | ${SUDO} tee /etc/apt/apt.conf.d/99rpp-proxy >/dev/null
else
    ${SUDO} rm -f /etc/apt/apt.conf.d/99rpp-proxy
fi

log "Accelerator access ready for ${target_user}: ACCEL_GID=${accel_gid:-<missing>} DRI_GID=${dri_gid:-<missing>}"