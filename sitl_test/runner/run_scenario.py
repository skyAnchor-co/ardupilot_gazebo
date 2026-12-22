#!/usr/bin/env python3
"""Runs one test scenario (a YAML file from scenarios/) in the running SITL simulation.

Start the simulation first with sitl_test/run_sitl.sh WITHOUT --mavproxy (the SITL MAVLink
port 5760 takes one client), or use run_tests.sh, which does it for each scenario.

Scenario file:
  name: precland_offset_1p5m          # optional, default: the file name
  description: ...                    # optional
  drone_model: iris_with_gimbal       # optional, Gazebo model of the drone
  target: {model: landing_pad, link: secondary_1_link}   # optional, the point to land on
  sim:                                # optional
    params: {SIM_WIND_SPD: 3}         # SITL parameters on top of config/arc-plnd.parm
  steps:                              # run in order, see steps.py
    - arm: {mode: GUIDED}
    - takeoff: {alt: 10}
  checks:                             # evaluated after the steps, see checks.py
    landing_error: {max_m: 0.3}

Before the steps the scenario waits for the ARC heartbeat, checks that the sim.params have the
given values in SITL and requests the position streams. run_tests.sh starts SITL with the
sim.params (from --write-params); with run_sitl.sh use its --params option.

Exit code: 0 all checks passed, 1 a check failed, 2 the scenario could not be run.
"""

import argparse
import inspect
import math
import os
import re
import subprocess
import sys
import traceback
from typing import Dict, List, Tuple

import yaml
from pymavlink import mavutil

from checks import CHECKS, CheckResult, run_check
from flight import Flight, FlightError, Pose2D, gz_pose, target_world_pose
from steps import STEPS, ScenarioContext

ARC_HEARTBEAT_TIMEOUT_S: float = 30.0
POSITION_STREAM_HZ: float = 5.0
SCENARIO_KEYS: Tuple[str, ...] = ("name", "description", "drone_model", "target", "sim", "steps", "checks")
# ArduPilot parameter names: upper case, digits and underscores, at most 16 characters.
PARAM_NAME_RE = re.compile(r"^[A-Z][A-Z0-9_]{0,15}$")


class ScenarioError(Exception):
    """The scenario file is invalid."""


def check_params(kind: str, name: str, function, params: Dict[str, object]) -> None:
    """Fails on an unknown name or wrong parameters before the flight starts, not in the middle."""
    try:
        inspect.signature(function).bind(None, **params)
    except TypeError as error:
        raise ScenarioError(f"{kind} '{name}': {error}") from None


def load_scenario(path: str) -> Dict[str, object]:
    with open(path, encoding="utf-8") as file:
        scenario = yaml.safe_load(file)
    if not isinstance(scenario, dict):
        raise ScenarioError("the file must be a mapping with steps and checks")
    unknown: List[str] = [key for key in scenario if key not in SCENARIO_KEYS]
    if unknown:
        raise ScenarioError(f"unknown keys {unknown}, allowed: {list(SCENARIO_KEYS)}")
    scenario.setdefault("name", os.path.splitext(os.path.basename(path))[0])
    scenario.setdefault("description", "")
    scenario.setdefault("drone_model", "iris_with_gimbal")
    # An empty key ("sim:" with everything below commented out) is null in YAML: no settings.
    target = scenario["target"] = scenario.get("target") or {}
    if not isinstance(target, dict) or any(key not in ("model", "link") for key in target):
        raise ScenarioError("target must be {model: ..., link: ...}")
    target.setdefault("model", "landing_pad")
    target.setdefault("link", "secondary_1_link")

    sim = scenario["sim"] = scenario.get("sim") or {}
    if not isinstance(sim, dict) or any(key != "params" for key in sim):
        raise ScenarioError("sim must be {params: {NAME: value, ...}}")
    sim_params = sim.setdefault("params", {}) or {}
    if not isinstance(sim_params, dict):
        raise ScenarioError("sim.params must be a mapping NAME: value")
    for name, value in sim_params.items():
        if not isinstance(name, str) or not PARAM_NAME_RE.match(name):
            raise ScenarioError(f"sim.params: '{name}' is not an ArduPilot parameter name")
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ScenarioError(f"sim.params: {name} must be a number, not {value!r}")
    sim["params"] = sim_params

    steps = scenario.get("steps")
    if not isinstance(steps, list) or not steps:
        raise ScenarioError("steps must be a non-empty list")
    parsed_steps: List[Tuple[str, Dict[str, object]]] = []
    for entry in steps:
        if not isinstance(entry, dict) or len(entry) != 1:
            raise ScenarioError(f"each step must be '- name: {{params}}', not {entry!r}")
        name, params = next(iter(entry.items()))
        params = params or {}
        if name not in STEPS:
            raise ScenarioError(f"unknown step '{name}', known: {', '.join(STEPS)}")
        check_params("step", name, STEPS[name], params)
        parsed_steps.append((name, params))
    scenario["steps"] = parsed_steps

    checks = scenario.get("checks")
    if not isinstance(checks, dict) or not checks:
        raise ScenarioError("checks must be a non-empty mapping")
    for name, params in checks.items():
        if name not in CHECKS:
            raise ScenarioError(f"unknown check '{name}', known: {', '.join(CHECKS)}")
        checks[name] = params or {}
        check_params("check", name, CHECKS[name], checks[name])
    return scenario


def write_params(params: Dict[str, float], path: str) -> None:
    """Writes the sim.params as a SITL defaults file ("NAME VALUE" lines; may be empty)."""
    with open(path, "w", encoding="utf-8") as file:
        for name, value in params.items():
            file.write(f"{name} {value}\n")


def verify_sim_params(flight: Flight, params: Dict[str, float]) -> None:
    """SITL ignores unknown names in a defaults file, so a misspelt parameter would silently
    not apply: every sim.params value is read back before the flight."""
    for name, expected in params.items():
        value = flight.get_param(name)
        if value is None:
            raise FlightError(f"sim.params: SITL has no parameter {name}")
        # PARAM_VALUE carries a float32.
        if not math.isclose(value, expected, rel_tol=1e-5, abs_tol=1e-6):
            raise FlightError(f"sim.params: {name} is {value:g} in SITL, not {expected:g} "
                              f"(was the simulation started with the scenario parameters?)")
    if params:
        flight.log("sim.params set: " + ", ".join(f"{name}={value:g}" for name, value in params.items()))


def run(scenario: Dict[str, object], url: str, tlog: str) -> List[CheckResult]:
    drone_model: str = scenario["drone_model"]
    target_model: str = scenario["target"]["model"]
    target_link: str = scenario["target"]["link"]
    # The EKF origin (LOCAL_POSITION_NED 0,0) is where the drone stands at start-up.
    spawn: Pose2D = gz_pose(drone_model)
    target: Pose2D = target_world_pose(target_model, target_link)
    # Gazebo world ENU (x east, y north) -> NED relative to the spawn point.
    context: ScenarioContext = ScenarioContext(Flight(url, tlog), drone_model, target_model, target_link,
                                               target.y - spawn.y, target.x - spawn.x)
    flight: Flight = context.flight
    flight.log(f"target {target_model}::{target_link} at N {context.target_north:.2f} "
               f"E {context.target_east:.2f} m from the start")

    flight.wait_until(lambda: flight.arc_heartbeat_seen, ARC_HEARTBEAT_TIMEOUT_S, "ARC heartbeat (1/192)")
    verify_sim_params(flight, scenario["sim"]["params"])
    flight.request_stream(mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, POSITION_STREAM_HZ)
    flight.request_stream(mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, POSITION_STREAM_HZ)

    for name, params in scenario["steps"]:
        STEPS[name](context, **params)

    return [run_check(context, name, params) for name, params in scenario["checks"].items()]


def main() -> int:
    parser = argparse.ArgumentParser(description="Runs one ARC SITL test scenario (see the module docstring).")
    parser.add_argument("scenario", help="scenario YAML file")
    parser.add_argument("--url", default="tcp:127.0.0.1:5760", help="SITL MAVLink connection (default: %(default)s)")
    parser.add_argument("--tlog", default="scenario.tlog", help="telemetry log of the run (default: %(default)s)")
    parser.add_argument("--check-only", action="store_true", help="only check the scenario file, no flight")
    parser.add_argument("--write-params", metavar="FILE",
                        help="only write the sim.params to FILE as a SITL defaults file, no flight")
    args: argparse.Namespace = parser.parse_args()

    try:
        scenario: Dict[str, object] = load_scenario(args.scenario)
    except (OSError, yaml.YAMLError, ScenarioError) as error:
        print(f"ERROR: invalid scenario {args.scenario}: {error}", file=sys.stderr)
        return 2
    if args.check_only:
        return 0
    if args.write_params:
        try:
            write_params(scenario["sim"]["params"], args.write_params)
        except OSError as error:
            print(f"ERROR: {error}", file=sys.stderr)
            return 2
        return 0
    print(f"Scenario {scenario['name']}: {scenario['description']}", flush=True)

    try:
        results: List[CheckResult] = run(scenario, args.url, args.tlog)
    except (FlightError, subprocess.TimeoutExpired, OSError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2
    except Exception:
        # A bug in a step or check: exit code 2 (not run), not 1 (read as a failed check).
        traceback.print_exc()
        return 2

    print()
    for result in results:
        print(f"{'PASS' if result.passed else 'FAIL'}  {result.name}: {result.detail}")
    passed: bool = all(result.passed for result in results)
    print(f"\n{'PASSED' if passed else 'FAILED'} ({sum(r.passed for r in results)}/{len(results)} checks), tlog: {args.tlog}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
