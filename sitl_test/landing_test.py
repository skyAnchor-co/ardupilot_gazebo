#!/usr/bin/env python3
"""Automated ARC precision landing flight in the running SITL simulation.

Start the simulation first with sitl_test/run_sitl.sh WITHOUT --mavproxy: the SITL MAVLink
port 5760 takes one client. The test takes off, flies to an offset from the landing target,
switches to LAND and checks:
  - the ARC heartbeat (component 192) arrives,
  - ArduPilot precision landing acquired the ARC target ("PrecLand: Target Found"),
  - the ARC reported ARC:ACTIVE and no ARC:ERROR while armed,
  - LANDING_TARGET arrived during the descent and the target was not lost,
  - the vehicle landed and disarmed within the time limit,
  - the horizontal landing error from the Gazebo ground truth.

The landing target point is a link of the landing pad model (default secondary_1_link: the
ARC trilateration origin is anchor 1, so LANDING_TARGET leads the drone there).

Exit code: 0 all checks passed, 1 a check failed, 2 the flight could not be run.
"""

import argparse
import math
import re
import subprocess
import sys
import time
from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

from pymavlink import mavutil

AUTOPILOT_SYSID: int = 1
AUTOPILOT_COMPID: int = 1
ARC_COMPID: int = 192
GCS_SYSID: int = 255
GCS_COMPID: int = 190

COPTER_MODE_GUIDED: int = 4
COPTER_MODE_LAND: int = 9

# Position target with only x, y, z used (velocity, acceleration and yaw ignored).
POSITION_ONLY_TYPE_MASK: int = 0b0000_1101_1111_1000

ARM_TIMEOUT_S: float = 180.0
TAKEOFF_TIMEOUT_S: float = 60.0
REPOSITION_TIMEOUT_S: float = 60.0
HOVER_S: float = 5.0
LAND_TIMEOUT_S: float = 120.0
POSITION_TOLERANCE_M: float = 0.5

# "- Pose [ XYZ (m) ] [ RPY (rad) ]:" followed by "[x y z]" and "[roll pitch yaw]" in the
# output of "gz model". "- Inertial Pose" does not match because of the leading "- ".
GZ_POSE_RE = re.compile(r"- Pose \[ XYZ \(m\) \] \[ RPY \(rad\) \]:\s*\[([^\]]+)\]\s*\[([^\]]+)\]")


class FlightError(Exception):
    """The flight could not continue (not a failed landing check)."""


@dataclass
class Pose2D:
    """Horizontal pose in the Gazebo world frame (ENU: x east, y north)."""
    x: float
    y: float
    yaw: float


@dataclass
class CheckResult:
    name: str
    passed: bool
    detail: str


def gz_pose(model: str, link: Optional[str] = None) -> Pose2D:
    """Pose of a model in the world, or of one of its links relative to the model."""
    command: List[str] = ["gz", "model", "-m", model] + (["-l", link] if link else ["-p"])
    result: subprocess.CompletedProcess = subprocess.run(command, capture_output=True, text=True, timeout=30)
    match: Optional[re.Match] = GZ_POSE_RE.search(result.stdout)
    if match is None:
        raise FlightError(f"no pose in the output of '{' '.join(command)}': {result.stdout[-300:]}{result.stderr[-300:]}")
    xyz: List[float] = [float(v) for v in match.group(1).split()]
    rpy: List[float] = [float(v) for v in match.group(2).split()]
    return Pose2D(xyz[0], xyz[1], rpy[2])


def target_world_pose(model: str, link: str) -> Pose2D:
    """World position of the target link (gz model -l gives the pose relative to the model)."""
    model_pose: Pose2D = gz_pose(model)
    link_pose: Pose2D = gz_pose(model, link)
    cos_yaw: float = math.cos(model_pose.yaw)
    sin_yaw: float = math.sin(model_pose.yaw)
    return Pose2D(model_pose.x + cos_yaw * link_pose.x - sin_yaw * link_pose.y,
                  model_pose.y + sin_yaw * link_pose.x + cos_yaw * link_pose.y,
                  model_pose.yaw + link_pose.yaw)


class Flight:
    """MAVLink connection to SITL with the vehicle and ARC state seen so far."""

    def __init__(self, url: str, tlog_path: str) -> None:
        self.mav = mavutil.mavlink_connection(url, source_system=GCS_SYSID, source_component=GCS_COMPID)
        self.mav.setup_logfile(tlog_path)
        self.start_time: float = time.monotonic()
        self.last_gcs_heartbeat: float = 0.0
        self.arc_heartbeat_seen: bool = False
        self.armed: bool = False
        self.relative_alt_m: float = 0.0
        self.north_m: Optional[float] = None
        self.east_m: Optional[float] = None
        # (time since start, component id, text)
        self.statustexts: List[Tuple[float, int, str]] = []
        # (time since start, x, y) of each LANDING_TARGET from the ARC
        self.landing_targets: List[Tuple[float, float, float]] = []
        self.printed_prearm: set = set()

    def now(self) -> float:
        return time.monotonic() - self.start_time

    def log(self, text: str) -> None:
        print(f"[{self.now():6.1f}] {text}", flush=True)

    def pump(self, duration_s: float) -> None:
        """Processes incoming messages for duration_s and keeps sending the GCS heartbeat.
        ArduPilot routes the ARC messages only to links on which it has seen a system."""
        end: float = time.monotonic() + duration_s
        while True:
            now: float = time.monotonic()
            if now - self.last_gcs_heartbeat >= 1.0:
                self.mav.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self.last_gcs_heartbeat = now
            remaining: float = end - now
            if remaining <= 0.0:
                return
            message = self.mav.recv_match(blocking=True, timeout=min(remaining, 0.2))
            if message is not None:
                self.handle(message)

    def handle(self, message) -> None:
        msg_type: str = message.get_type()
        sysid: int = message.get_srcSystem()
        compid: int = message.get_srcComponent()
        if sysid != AUTOPILOT_SYSID:
            return
        if msg_type == "HEARTBEAT":
            if compid == AUTOPILOT_COMPID:
                self.armed = (message.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
            elif compid == ARC_COMPID and not self.arc_heartbeat_seen:
                self.arc_heartbeat_seen = True
                self.log("ARC heartbeat (1/192)")
        elif msg_type == "STATUSTEXT":
            text: str = message.text
            self.statustexts.append((self.now(), compid, text))
            if text.startswith("PreArm"):
                # Repeated every few seconds until the EKF is ready: print each text once.
                if text in self.printed_prearm:
                    return
                self.printed_prearm.add(text)
            self.log(f"{'ARC' if compid == ARC_COMPID else 'AP '}: {text}")
        elif msg_type == "LANDING_TARGET" and compid == ARC_COMPID:
            self.landing_targets.append((self.now(), message.x, message.y))
        elif msg_type == "GLOBAL_POSITION_INT" and compid == AUTOPILOT_COMPID:
            self.relative_alt_m = message.relative_alt / 1000.0
        elif msg_type == "LOCAL_POSITION_NED" and compid == AUTOPILOT_COMPID:
            self.north_m = message.x
            self.east_m = message.y

    def wait_until(self, condition: Callable[[], bool], timeout_s: float, what: str) -> None:
        end: float = time.monotonic() + timeout_s
        while not condition():
            if time.monotonic() >= end:
                raise FlightError(f"timeout after {timeout_s:.0f} s: {what}")
            self.pump(0.2)

    def command(self, command: int, *params: float) -> None:
        values: List[float] = list(params) + [0.0] * (7 - len(params))
        self.mav.mav.command_long_send(AUTOPILOT_SYSID, AUTOPILOT_COMPID, command, 0, *values)

    def set_mode(self, custom_mode: int) -> None:
        self.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, custom_mode)

    def request_stream(self, message_id: int, rate_hz: float) -> None:
        self.command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, message_id, 1e6 / rate_hz)

    def go_to(self, north_m: float, east_m: float, alt_m: float) -> None:
        self.mav.mav.set_position_target_local_ned_send(0, AUTOPILOT_SYSID, AUTOPILOT_COMPID,
                                                        mavutil.mavlink.MAV_FRAME_LOCAL_NED, POSITION_ONLY_TYPE_MASK,
                                                        north_m, east_m, -alt_m, 0, 0, 0, 0, 0, 0, 0, 0)

    def distance_to(self, north_m: float, east_m: float) -> float:
        if self.north_m is None or self.east_m is None:
            return math.inf
        return math.hypot(self.north_m - north_m, self.east_m - east_m)

    def texts_between(self, start: float, end: float) -> List[Tuple[float, int, str]]:
        return [entry for entry in self.statustexts if start <= entry[0] <= end]


def run_flight(args: argparse.Namespace) -> List[CheckResult]:
    # The EKF origin (LOCAL_POSITION_NED 0,0) is where the drone stands at start-up.
    spawn: Pose2D = gz_pose(args.drone_model)
    target: Pose2D = target_world_pose(args.target_model, args.target_link)
    # Gazebo world ENU (x east, y north) -> NED relative to the spawn point.
    target_north: float = target.y - spawn.y
    target_east: float = target.x - spawn.x
    hover_north: float = target_north + args.offset_north
    hover_east: float = target_east + args.offset_east

    flight: Flight = Flight(args.url, args.tlog)
    flight.log(f"target {args.target_model}::{args.target_link} at N {target_north:.2f} E {target_east:.2f} m from the start")

    flight.wait_until(lambda: flight.arc_heartbeat_seen, 30.0, "ARC heartbeat (1/192)")
    flight.request_stream(mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5.0)
    flight.request_stream(mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 5.0)

    # GUIDED and arming are refused until the EKF uses GPS (about 40 s after start).
    flight.log("waiting for GUIDED and arming")
    end: float = time.monotonic() + ARM_TIMEOUT_S
    while not flight.armed:
        if time.monotonic() >= end:
            raise FlightError(f"not armed after {ARM_TIMEOUT_S:.0f} s")
        flight.set_mode(COPTER_MODE_GUIDED)
        flight.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        flight.pump(2.0)
    armed_at: float = flight.now()
    flight.log("armed")

    flight.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, args.alt)
    flight.wait_until(lambda: flight.relative_alt_m >= 0.95 * args.alt, TAKEOFF_TIMEOUT_S, f"takeoff to {args.alt:.0f} m")
    flight.log(f"at {flight.relative_alt_m:.1f} m, flying to N {hover_north:.2f} E {hover_east:.2f}")

    flight.go_to(hover_north, hover_east, args.alt)
    flight.wait_until(lambda: flight.distance_to(hover_north, hover_east) <= POSITION_TOLERANCE_M,
                      REPOSITION_TIMEOUT_S, "reaching the offset position")
    flight.log(f"at the offset position, hovering {HOVER_S:.0f} s")
    flight.pump(HOVER_S)

    flight.set_mode(COPTER_MODE_LAND)
    land_at: float = flight.now()
    flight.log("LAND")
    landed: bool = True
    try:
        flight.wait_until(lambda: not flight.armed, LAND_TIMEOUT_S, "disarm after landing")
    except FlightError as error:
        landed = False
        flight.log(str(error))
    disarmed_at: float = flight.now()
    if landed:
        flight.log("landed and disarmed")

    # --- Checks ---
    results: List[CheckResult] = []
    flight_texts: List[Tuple[float, int, str]] = flight.texts_between(armed_at, disarmed_at)
    descent_texts: List[Tuple[float, int, str]] = flight.texts_between(land_at, disarmed_at)

    def first_text(texts: List[Tuple[float, int, str]], compid: int, prefix: str) -> Optional[Tuple[float, int, str]]:
        return next((entry for entry in texts if entry[1] == compid and entry[2].startswith(prefix)), None)

    found = first_text(flight_texts, AUTOPILOT_COMPID, "PrecLand: Target Found")
    results.append(CheckResult("precision landing acquired the target", found is not None,
                               f"at {found[0] - armed_at:.1f} s after arming" if found else "no 'PrecLand: Target Found'"))
    active = first_text(flight_texts, ARC_COMPID, "ARC:ACTIVE")
    results.append(CheckResult("ARC:ACTIVE", active is not None,
                               f"at {active[0] - armed_at:.1f} s after arming" if active else "not reported while armed"))
    errors: List[str] = [entry[2] for entry in flight_texts if entry[1] == ARC_COMPID and entry[2].startswith("ARC:ERROR")]
    results.append(CheckResult("no ARC:ERROR while armed", not errors, ", ".join(errors) if errors else "none"))
    lost = first_text(descent_texts, AUTOPILOT_COMPID, "PrecLand: Target Lost")
    results.append(CheckResult("target not lost during descent", lost is None,
                               f"lost at {lost[0] - land_at:.1f} s after LAND" if lost else "not lost"))

    descent_s: float = max(disarmed_at - land_at, 1e-3)
    descent_lt: int = sum(1 for entry in flight.landing_targets if land_at <= entry[0] <= disarmed_at)
    rate_hz: float = descent_lt / descent_s
    results.append(CheckResult("LANDING_TARGET rate during descent", rate_hz >= args.min_lt_rate,
                               f"{rate_hz:.1f} Hz ({descent_lt} in {descent_s:.1f} s), minimum {args.min_lt_rate:.1f} Hz"))

    results.append(CheckResult("landed and disarmed", landed,
                               f"{descent_s:.1f} s after LAND" if landed else f"still armed after {LAND_TIMEOUT_S:.0f} s"))

    if landed:
        drone: Pose2D = gz_pose(args.drone_model)
        target_now: Pose2D = target_world_pose(args.target_model, args.target_link)
        error_m: float = math.hypot(drone.x - target_now.x, drone.y - target_now.y)
        last_lt: str = ""
        if flight.landing_targets:
            last_lt = f"; last LANDING_TARGET x {flight.landing_targets[-1][1]:.2f} y {flight.landing_targets[-1][2]:.2f} m"
        results.append(CheckResult("landing error (Gazebo ground truth)", error_m <= args.max_error,
                                   f"{error_m:.2f} m (N {drone.y - target_now.y:+.2f} E {drone.x - target_now.x:+.2f}), "
                                   f"maximum {args.max_error:.2f} m{last_lt}"))
    return results


def main() -> int:
    parser = argparse.ArgumentParser(description="ARC precision landing flight test in SITL (see the module docstring).")
    parser.add_argument("--url", default="tcp:127.0.0.1:5760", help="SITL MAVLink connection (default: %(default)s)")
    parser.add_argument("--tlog", default="landing_test.tlog", help="telemetry log of the test (default: %(default)s)")
    parser.add_argument("--alt", type=float, default=10.0, help="takeoff altitude in m (default: %(default)s)")
    # Small default offset: from about 4 m the ARC stops sending LANDING_TARGET for 1-2 s at the
    # start of the descent (to be investigated in the firmware), see the larger offsets with these options.
    parser.add_argument("--offset-north", type=float, default=1.5, help="hover position north of the target in m (default: %(default)s)")
    parser.add_argument("--offset-east", type=float, default=0.0, help="hover position east of the target in m (default: %(default)s)")
    parser.add_argument("--max-error", type=float, default=0.3, help="maximum horizontal landing error in m (default: %(default)s)")
    parser.add_argument("--min-lt-rate", type=float, default=5.0, help="minimum LANDING_TARGET rate during the descent in Hz (default: %(default)s)")
    parser.add_argument("--drone-model", default="iris_with_gimbal", help="Gazebo model of the drone (default: %(default)s)")
    parser.add_argument("--target-model", default="landing_pad", help="Gazebo model with the target (default: %(default)s)")
    parser.add_argument("--target-link", default="secondary_1_link", help="link of the target model to land on (default: %(default)s)")
    args: argparse.Namespace = parser.parse_args()

    try:
        results: List[CheckResult] = run_flight(args)
    except (FlightError, subprocess.TimeoutExpired, OSError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2

    print()
    for result in results:
        print(f"{'PASS' if result.passed else 'FAIL'}  {result.name}: {result.detail}")
    passed: bool = all(result.passed for result in results)
    print(f"\n{'PASSED' if passed else 'FAILED'} ({sum(r.passed for r in results)}/{len(results)} checks), tlog: {args.tlog}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
