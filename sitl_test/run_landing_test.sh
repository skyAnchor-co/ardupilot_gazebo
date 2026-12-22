#!/usr/bin/env bash
# Runs the whole ARC precision landing test from one command: starts the simulation
# (run_sitl.sh, headless unless --gui), flies the landing (landing_test.py), stops the simulation and
# returns the result. All logs of the run go to one directory.
set -euo pipefail

usage() {
    cat <<EOF
Usage: $(basename "$0") [--gui] [RUN_DIR] [-- LANDING_TEST_OPTIONS...]

  --gui                 Gazebo with its window (default: server only, no window)
  RUN_DIR               directory for the logs (default: sitl_test/runs/<date_time>)
  LANDING_TEST_OPTIONS  passed to landing_test.py, e.g. -- --offset-north 3 --max-error 0.2

Exit code: 0 test passed, 1 a check failed, 2 the simulation or the flight could not be run.
Logs in RUN_DIR: run_sitl.log, gazebo.log, sitl.log, landing_test.log, landing_test.tlog
EOF
}

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# SITL listens on this port as soon as it starts (it waits there for the first client).
SITL_PORT=5760
SITL_START_TIMEOUT_S=90

SIM_ARGS=()
RUN_DIR=""
TEST_ARGS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --gui) SIM_ARGS+=(--gui) ;;
        --) shift; TEST_ARGS=("$@"); break ;;
        -*) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
        *) RUN_DIR="$1" ;;
    esac
    shift
done

# Without pymavlink the test would end with a Python traceback (exit code 1, read as FAIL).
if ! python3 -c "import pymavlink" 2>/dev/null; then
    echo "pymavlink not available for python3 (activate the Python venv with pymavlink)" >&2
    exit 2
fi

RUN_DIR="${RUN_DIR:-$SCRIPT_DIR/runs/$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$RUN_DIR"
RUN_DIR="$(cd -- "$RUN_DIR" && pwd)"
echo "Landing test, logs: $RUN_DIR"

# --- Simulation ---
# run_sitl.sh owns Gazebo and SITL: SIGTERM makes it stop both and exit.
SIM_PID=""
stop_simulation() {
    if [[ -n "$SIM_PID" ]] && kill -0 "$SIM_PID" 2>/dev/null; then
        kill -TERM "$SIM_PID" 2>/dev/null || true
        wait "$SIM_PID" 2>/dev/null || true
    fi
    SIM_PID=""
}
# Ctrl+C reaches only this script: background jobs of a non-interactive bash ignore SIGINT.
trap 'trap "" INT TERM HUP; stop_simulation; exit 130' INT TERM HUP
trap stop_simulation EXIT

"$SCRIPT_DIR/run_sitl.sh" "${SIM_ARGS[@]}" "$RUN_DIR" > "$RUN_DIR/run_sitl.log" 2>&1 < /dev/null &
SIM_PID=$!

deadline=$((SECONDS + SITL_START_TIMEOUT_S))
until ss -ltnH "sport = :$SITL_PORT" | grep -q .; do
    if ! kill -0 "$SIM_PID" 2>/dev/null; then
        echo "Simulation did not start, run_sitl.log:" >&2
        cat "$RUN_DIR/run_sitl.log" >&2
        exit 2
    fi
    if (( SECONDS >= deadline )); then
        echo "SITL not listening on port $SITL_PORT after ${SITL_START_TIMEOUT_S} s, see $RUN_DIR" >&2
        exit 2
    fi
    sleep 0.5
done
echo "Simulation running"

# --- Flight ---
set +e
"$SCRIPT_DIR/landing_test.py" --tlog "$RUN_DIR/landing_test.tlog" "${TEST_ARGS[@]}" 2>&1 \
    | tee "$RUN_DIR/landing_test.log"
TEST_RC=${PIPESTATUS[0]}
set -e

echo "Stopping the simulation..."
stop_simulation

case "$TEST_RC" in
    0) echo "LANDING TEST PASSED, logs: $RUN_DIR" ;;
    1) echo "LANDING TEST FAILED, logs: $RUN_DIR" ;;
    *) echo "LANDING TEST NOT RUN (error $TEST_RC), logs: $RUN_DIR"; TEST_RC=2 ;;
esac
exit "$TEST_RC"
