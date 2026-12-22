#!/usr/bin/env bash
# Runs ARC SITL test scenarios: for each scenario file a fresh simulation (run_sitl.sh),
# the scenario (runner/run_scenario.py) and the stop of the simulation; then a summary.
set -euo pipefail

usage() {
    cat <<EOF
Usage: $(basename "$0") [--gui] [--no-camera] [--out DIR] SCENARIO.yaml...

  --gui        Gazebo with its window (default: server only, no window)
  --no-camera  no rendering of the gimbal camera: for machines without a GPU or display
  --out DIR    directory for the logs (default: sitl_test/runs/<date_time>),
               one subdirectory per scenario
  SCENARIO     scenario files, e.g. scenarios/precland_offset_1p5m.yaml or all: scenarios/*.yaml

Exit code: 0 all scenarios passed, 1 a check failed, 2 a scenario could not be run.
Logs per scenario: scenario.log, scenario.tlog, scenario.parm, run_sitl.log, gazebo.log, sitl.log
EOF
}

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# SITL listens on this port as soon as it starts (it waits there for the first client).
SITL_PORT=5760
SITL_START_TIMEOUT_S=90

SIM_ARGS=()
OUT_DIR=""
SCENARIOS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --gui) SIM_ARGS+=(--gui) ;;
        --no-camera) SIM_ARGS+=(--no-camera) ;;
        --out) OUT_DIR="${2:?--out needs a directory}"; shift ;;
        -*) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
        *) SCENARIOS+=("$1") ;;
    esac
    shift
done
if [[ ${#SCENARIOS[@]} -eq 0 ]]; then
    echo "No scenario given" >&2
    usage >&2
    exit 2
fi

# Without pymavlink the scenario would end with a Python traceback (exit code 1, read as FAIL).
if ! python3 -c "import pymavlink, yaml" 2>/dev/null; then
    echo "pymavlink or PyYAML not available for python3 (activate the Python venv)" >&2
    exit 2
fi

# All scenario files are checked before the first simulation starts: an invalid one should
# not be found only after the others have run. Each gets a log subdirectory by its file name.
declare -A SEEN_NAMES=()
for scenario in "${SCENARIOS[@]}"; do
    "$SCRIPT_DIR/runner/run_scenario.py" --check-only "$scenario" || exit 2
    name="$(basename "$scenario" .yaml)"
    if [[ -n "${SEEN_NAMES[$name]:-}" ]]; then
        echo "Scenario file name given twice: $name" >&2
        exit 2
    fi
    SEEN_NAMES[$name]=1
done

OUT_DIR="${OUT_DIR:-$SCRIPT_DIR/runs/$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$OUT_DIR"
OUT_DIR="$(cd -- "$OUT_DIR" && pwd)"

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

# Starts the simulation for scenario $2 in $1 and waits until SITL listens. Returns 1 if it
# does not start. The sim.params of the scenario go to SITL through scenario.parm.
start_simulation() {
    local run_dir="$1"
    local scenario="$2"
    local params=()
    "$SCRIPT_DIR/runner/run_scenario.py" --write-params "$run_dir/scenario.parm" "$scenario" || return 1
    if [[ -s "$run_dir/scenario.parm" ]]; then
        params=(--params "$run_dir/scenario.parm")
    fi
    "$SCRIPT_DIR/run_sitl.sh" "${SIM_ARGS[@]}" "${params[@]}" "$run_dir" > "$run_dir/run_sitl.log" 2>&1 < /dev/null &
    SIM_PID=$!
    local deadline=$((SECONDS + SITL_START_TIMEOUT_S))
    until ss -ltnH "sport = :$SITL_PORT" | grep -q .; do
        if ! kill -0 "$SIM_PID" 2>/dev/null; then
            echo "Simulation did not start, run_sitl.log:" >&2
            cat "$run_dir/run_sitl.log" >&2
            return 1
        fi
        if (( SECONDS >= deadline )); then
            echo "SITL not listening on port $SITL_PORT after ${SITL_START_TIMEOUT_S} s" >&2
            return 1
        fi
        sleep 0.5
    done
}

# --- Scenarios ---
RESULTS=()
FINAL_RC=0
for scenario in "${SCENARIOS[@]}"; do
    name="$(basename "$scenario" .yaml)"
    run_dir="$OUT_DIR/$name"
    mkdir -p "$run_dir"
    echo "=== $name (logs: $run_dir)"
    started=$SECONDS

    if start_simulation "$run_dir" "$scenario"; then
        set +e
        "$SCRIPT_DIR/runner/run_scenario.py" --tlog "$run_dir/scenario.tlog" "$scenario" 2>&1 \
            | tee "$run_dir/scenario.log"
        rc=${PIPESTATUS[0]}
        set -e
    else
        rc=2
    fi
    echo "Stopping the simulation..."
    stop_simulation

    case "$rc" in
        0) result="PASS" ;;
        1) result="FAIL" ;;
        *) result="ERROR"; rc=2 ;;
    esac
    RESULTS+=("$(printf '%-5s  %4d s  %s' "$result" $((SECONDS - started)) "$name")")
    # An error (scenario not run) outranks a failed check.
    if (( rc > FINAL_RC )); then
        FINAL_RC=$rc
    fi
done

echo
echo "=== Summary (logs: $OUT_DIR)"
printf '%s\n' "${RESULTS[@]}"
case "$FINAL_RC" in
    0) echo "ALL PASSED" ;;
    1) echo "FAILED" ;;
    *) echo "ERROR: a scenario could not be run" ;;
esac
exit "$FINAL_RC"
