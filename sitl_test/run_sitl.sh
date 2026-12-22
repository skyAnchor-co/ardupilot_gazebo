#!/usr/bin/env bash
# Starts the ARC SITL environment from one command: the Gazebo server (SaPlugin with the
# ARC firmware library, ArduPilotPlugin) and ArduCopter SITL with the ARC precision
# landing parameters. Stopping the script (Ctrl+C) or the end of either process stops both.
set -euo pipefail

usage() {
    cat <<EOF
Usage: $(basename "$0") [--gui] [--no-camera] [--mavproxy] [--params FILE] [RUN_DIR]

  --gui            Gazebo with its window (default: server only, no window)
  --no-camera      world without the rendering (Sensors) system: the gimbal camera is not
                   rendered, so no GPU or display is needed (CI servers)
  --mavproxy       MAVProxy in this terminal for manual flying; quit it with 'exit'
  --params FILE    extra SITL parameters ("NAME VALUE" lines) on top of config/arc-plnd.parm
  RUN_DIR          directory for eeprom.bin and the logs (default: sitl_test/runs/<date_time>)

Environment:
  ARDUPILOT_DIR  ArduPilot checkout with a built SITL (default: ../ardupilot next to this repo)

Connections while running:
  SITL MAVLink  tcp:127.0.0.1:5760 (one client; with --mavproxy also udp 127.0.0.1:14550)
  ARC Web       ws://127.0.0.1:8765
EOF
}

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-$REPO_DIR/../ardupilot}"
ARDUCOPTER="$ARDUPILOT_DIR/build/sitl/bin/arducopter"
PARAM_FILE="$REPO_DIR/config/arc-plnd.parm"
SA_PLUGIN_LIB="$REPO_DIR/build/libSaPlugin.so"

# SaPlugin prints this once the ARC radar objects exist (the world is loaded and running).
READY_LINE="SaWebSocketServer: listening"
READY_TIMEOUT_S=60

GUI=0
NO_CAMERA=0
MAVPROXY=0
EXTRA_PARAM_FILE=""
RUN_DIR=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --gui) GUI=1 ;;
        --no-camera) NO_CAMERA=1 ;;
        --mavproxy) MAVPROXY=1 ;;
        --params) EXTRA_PARAM_FILE="${2:?--params needs a file}"; shift ;;
        -h|--help) usage; exit 0 ;;
        -*) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
        *) RUN_DIR="$1" ;;
    esac
    shift
done

# --- Checks before starting anything ---
if [[ ! -x "$ARDUCOPTER" ]]; then
    echo "ArduCopter SITL not found: $ARDUCOPTER" >&2
    echo "Build it: cd $ARDUPILOT_DIR && ./waf configure --board sitl && ./waf copter" >&2
    exit 1
fi
if [[ ! -f "$SA_PLUGIN_LIB" ]]; then
    echo "SaPlugin not built: $SA_PLUGIN_LIB" >&2
    echo "Build it: cd $REPO_DIR && GZ_VERSION=jetty cmake --build build" >&2
    exit 1
fi
# SITL reads the comma-separated defaults files left to right, later ones override.
DEFAULTS="$PARAM_FILE"
if [[ -n "$EXTRA_PARAM_FILE" ]]; then
    if [[ ! -f "$EXTRA_PARAM_FILE" ]]; then
        echo "Parameter file not found: $EXTRA_PARAM_FILE" >&2
        exit 1
    fi
    EXTRA_PARAM_FILE="$(cd -- "$(dirname -- "$EXTRA_PARAM_FILE")" && pwd)/$(basename -- "$EXTRA_PARAM_FILE")"
    if [[ "$EXTRA_PARAM_FILE" == *,* ]]; then
        echo "Parameter file path must not contain a comma: $EXTRA_PARAM_FILE" >&2
        exit 1
    fi
    DEFAULTS="$DEFAULTS,$EXTRA_PARAM_FILE"
fi
if [[ $MAVPROXY -eq 1 ]] && ! command -v mavproxy.py >/dev/null; then
    echo "mavproxy.py not in PATH (activate the Python venv with MAVProxy)" >&2
    exit 1
fi
# A second simulation would collide on the fixed ports (9002, 5760, 5762, 8765).
# The Gazebo process is gz-sim-main ("gz sim" only while the gz launcher runs).
if pgrep -f "gz-sim-main|gz sim" >/dev/null || pgrep -x arducopter >/dev/null; then
    echo "Gazebo or ArduCopter SITL is already running:" >&2
    pgrep -af "gz-sim-main|gz sim|arducopter" >&2 || true
    exit 1
fi

RUN_DIR="${RUN_DIR:-$SCRIPT_DIR/runs/$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$RUN_DIR"
RUN_DIR="$(cd -- "$RUN_DIR" && pwd)"
# Device and inode of RUN_DIR: they stay the same when the directory is moved or deleted
# while the simulators run (its path does not).
RUN_DIR_ID="$(stat -c %d:%i "$RUN_DIR")"

# --- Cleanup ---
# The simulator processes of this run are found by their working directory (RUN_DIR), not by
# the PIDs recorded at start, and are stopped with their process groups (setsid): first
# SIGTERM (clean exit), then SIGKILL after a timeout. Not SIGINT: background jobs of a
# non-interactive bash ignore it.
GZ_PID=""
SITL_PID=""

# PIDs of this run's processes whose command line matches the pattern.
run_pids() {
    local pattern="$1"
    local pid
    for pid in $(pgrep -f "$pattern"); do
        if [[ "$(stat -L -c %d:%i "/proc/$pid/cwd" 2>/dev/null)" == "$RUN_DIR_ID" ]]; then
            echo "$pid"
        fi
    done
}

# Sends a signal to each PID and, when it leads a process group, to the whole group.
signal_pids() {
    local signal="$1"
    shift
    local pid
    for pid in "$@"; do
        kill "-$signal" -- "-$pid" 2>/dev/null || kill "-$signal" "$pid" 2>/dev/null || true
    done
}

stop_run_processes() {
    local name="$1"
    local pattern="$2"
    local timeout_s="$3"
    local pids
    pids="$(run_pids "$pattern")"
    if [[ -z "$pids" ]]; then
        return 0
    fi
    # shellcheck disable=SC2086  # one PID per word
    signal_pids TERM $pids
    for _ in $(seq $((timeout_s * 10))); do
        if [[ -z "$(run_pids "$pattern")" ]]; then
            return 0
        fi
        sleep 0.1
    done
    echo "$name did not stop within ${timeout_s} s after SIGTERM, sending SIGKILL" >&2
    # shellcheck disable=SC2086
    signal_pids KILL $(run_pids "$pattern")
}

cleanup() {
    # Stopping takes a few seconds: further Ctrl+C, SIGTERM or a closed terminal must not
    # interrupt it, and a failed write to a closed terminal must not end it (set -e).
    trap '' INT TERM HUP
    trap - EXIT
    set +e
    echo "Stopping ArduCopter SITL and Gazebo..."
    # SITL first: it handles SIGTERM in its main loop, which runs only while Gazebo steps.
    stop_run_processes "ArduCopter SITL" "arducopter" 3
    stop_run_processes "Gazebo" "gz-sim-main|gz sim" 10
    echo "Stopped. Logs: $RUN_DIR"
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

# --- Gazebo ---
GZ_ARGS=(-r)
if [[ $GUI -eq 0 ]]; then
    GZ_ARGS+=(-s)
fi
WORLD_FILE="$REPO_DIR/worlds/arc_landing_pad.sdf"
if [[ $NO_CAMERA -eq 1 ]]; then
    # Only the Sensors system renders (the gimbal camera). IMU and GPS for ArduPilot come from
    # the Imu and NavSat systems, so the flight does not change without it.
    WORLD_FILE="$RUN_DIR/arc_landing_pad_no_camera.sdf"
    perl -0pe 's{\n[ \t]*<plugin\s+filename="gz-sim-sensors-system".*?</plugin>}{}s' \
        "$REPO_DIR/worlds/arc_landing_pad.sdf" > "$WORLD_FILE"
    if grep -q "gz-sim-sensors-system" "$WORLD_FILE"; then
        echo "Could not remove the Sensors system from the world" >&2
        exit 1
    fi
fi
echo "Gazebo: $([[ $GUI -eq 1 ]] && echo "with window" || echo "server only")$([[ $NO_CAMERA -eq 1 ]] && echo ", no camera"), log $RUN_DIR/gazebo.log"
(
    cd "$RUN_DIR"
    export SIM_WORLD="$WORLD_FILE"
    exec setsid bash "$REPO_DIR/run-simulation.sh" "${GZ_ARGS[@]}"
) > "$RUN_DIR/gazebo.log" 2>&1 < /dev/null &
GZ_PID=$!

deadline=$((SECONDS + READY_TIMEOUT_S))
until grep -q "$READY_LINE" "$RUN_DIR/gazebo.log" 2>/dev/null; do
    if ! kill -0 "$GZ_PID" 2>/dev/null; then
        echo "Gazebo exited during start-up. Last log lines:" >&2
        tail -n 20 "$RUN_DIR/gazebo.log" >&2
        exit 1
    fi
    if (( SECONDS >= deadline )); then
        echo "SaPlugin not ready after ${READY_TIMEOUT_S} s (no '$READY_LINE' in gazebo.log)" >&2
        exit 1
    fi
    sleep 0.5
done
echo "Gazebo ready (SaPlugin running)"

# --- ArduCopter SITL ---
# Same arguments as sim_vehicle.py -v ArduCopter --model JSON. With --model JSON the binary
# loads no frame defaults, so -w plus arc-plnd.parm gives the complete parameter set.
echo "SITL parameters: ${DEFAULTS//,/ + }"
echo "ArduCopter SITL: log $RUN_DIR/sitl.log"
(
    cd "$RUN_DIR"
    exec setsid "$ARDUCOPTER" --model JSON --speedup 1 --slave 0 --sim-address=127.0.0.1 -I0 \
        -w --defaults "$DEFAULTS"
) > "$RUN_DIR/sitl.log" 2>&1 < /dev/null &
SITL_PID=$!

# --- Run ---
if [[ $MAVPROXY -eq 1 ]]; then
    # Same connections as sim_vehicle.py: --sitl feeds the RC input of SITL.
    (
        cd "$RUN_DIR"
        mavproxy.py --retries 5 --master tcp:127.0.0.1:5760 --sitl 127.0.0.1:5501 --out 127.0.0.1:14550
    ) || true
else
    echo "Running. SITL MAVLink tcp:127.0.0.1:5760, ARC Web ws://127.0.0.1:8765. Ctrl+C stops everything."
    wait -n "$GZ_PID" "$SITL_PID" || true
    if ! kill -0 "$GZ_PID" 2>/dev/null; then
        echo "Gazebo exited, see $RUN_DIR/gazebo.log" >&2
    fi
    if ! kill -0 "$SITL_PID" 2>/dev/null; then
        echo "ArduCopter SITL exited, see $RUN_DIR/sitl.log" >&2
    fi
    exit 1
fi
