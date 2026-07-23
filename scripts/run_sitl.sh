#!/usr/bin/env bash
# Start PX4 SITL: x500_depth (forward depth camera) in the opx_obstacles world.
# Usage: ./scripts/run_sitl.sh [world_name] [HEADLESS=1 ./scripts/run_sitl.sh]
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4="$DIR/PX4-Autopilot"
WORLD="${1:-opx_obstacles}"

# PX4 attaches to any ALREADY-RUNNING gz server (whatever world it has!) instead
# of starting ours — refuse to start next to one.
if gz topic -l 2>/dev/null | grep -q "^/world/.*/clock"; then
    echo "ERROR: a Gazebo server is already running:" >&2
    gz topic -l | grep -m1 "^/world/.*/clock" | sed 's|/world/\(.*\)/clock|  world: \1|' >&2
    echo "Kill it first:  pkill -f 'gz sim'" >&2
    exit 1
fi

if [ ! -x "$PX4/build/px4_sitl_default/bin/px4" ]; then
    echo ">> PX4 SITL not built yet — building (first time takes ~10 min)..."
    make -C "$PX4" px4_sitl 2>&1 | tail -3
fi

# PX4's generated gz_env.sh overrides PX4_GZ_WORLDS at startup, so an env var
# cannot point it at our worlds dir — symlink our worlds into PX4's dir instead.
for w in "$DIR"/ros2_ws/src/opx_bringup/worlds/*.sdf; do
    ln -sf "$w" "$PX4/Tools/simulation/gz/worlds/$(basename "$w")"
done
# Build the resource path from scratch: the inherited one (bashrc) contains
# ~/ardupilot_gazebo/models whose x500/x500_base SHADOW PX4's — the drone then
# spawns without the OakD-Lite depth camera and with a mismatched IMU setup.
# Our models dir goes FIRST on purpose: it carries a low-res OakD-Lite
# (RGB 640x360@10, depth 320x240@15) that shadows PX4's 1080p one — rendering
# the stock camera tanks the real-time factor.
export GZ_SIM_RESOURCE_PATH="$DIR/ros2_ws/src/opx_bringup/models:$PX4/Tools/simulation/gz/models:$PX4/Tools/simulation/gz/worlds"

# Render on the NVIDIA GPU (PRIME offload) — default lands on iGPU/software
# and the depth camera crawls.
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia

export PX4_SIM_MODEL=gz_x500_depth
export PX4_GZ_WORLD="$WORLD"

# PX4 persists parameters + learned sensor cal in rootfs across SITL runs;
# crashes corrupt them (mag cal, baro bias -> metres of EKF altitude error).
# RESET_PARAMS=1 wipes to factory defaults.
if [ -n "${RESET_PARAMS:-}" ]; then
    rm -f "$PX4/build/px4_sitl_default/rootfs/parameters"*.bson \
          "$PX4/build/px4_sitl_default/rootfs/dataman"
    echo ">> SITL parameters reset to defaults"
fi

# gz-transport otherwise advertises on docker0 (172.17.0.1) and the ros_gz
# bridge never receives data — pin everything to loopback. Same for DDS.
export GZ_IP=127.0.0.1

echo ">> world: $WORLD   model: $PX4_SIM_MODEL"
if [ -z "${HEADLESS:-}" ]; then
    # GUI client attaches to the server that PX4 spawns
    (sleep 6 && gz sim -g >/dev/null 2>&1) &
fi
cd "$PX4"
if [ -t 0 ]; then
    exec ./build/px4_sitl_default/bin/px4       # interactive pxh> console
else
    exec ./build/px4_sitl_default/bin/px4 -d    # daemon mode: no console spam in logs
fi
