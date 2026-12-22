#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

export GZ_SIM_SYSTEM_PLUGIN_PATH="$PROJECT_DIR/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$PROJECT_DIR/models:$PROJECT_DIR/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

# NVIDIA PRIME offload only when the NVIDIA driver is loaded: on other machines (and on
# servers without a GPU) these variables make OpenGL fail.
if [[ -e /proc/driver/nvidia/version ]]; then
    export __NV_PRIME_RENDER_OFFLOAD=1
    export __GLX_VENDOR_LIBRARY_NAME=nvidia
fi

# SIM_WORLD selects another world file, e.g. the one without the camera from run_sitl.sh --no-camera.
exec gz sim -v4 "$@" "${SIM_WORLD:-$PROJECT_DIR/worlds/arc_landing_pad.sdf}"
