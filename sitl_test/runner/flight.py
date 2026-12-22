"""MAVLink connection to ArduCopter SITL and the Gazebo ground truth for the scenario tests."""

import math
import re
import subprocess
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

from pymavlink import mavutil

AUTOPILOT_SYSID: int = 1
AUTOPILOT_COMPID: int = 1
ARC_COMPID: int = 192
GCS_SYSID: int = 255
GCS_COMPID: int = 190

# Position target with only x, y, z used (velocity, acceleration and yaw ignored).
POSITION_ONLY_TYPE_MASK: int = 0b0000_1101_1111_1000

# "- Pose [ XYZ (m) ] [ RPY (rad) ]:" followed by "[x y z]" and "[roll pitch yaw]" in the
# output of "gz model". "- Inertial Pose" does not match because of the leading "- ".
GZ_POSE_RE = re.compile(r"- Pose \[ XYZ \(m\) \] \[ RPY \(rad\) \]:\s*\[([^\]]+)\]\s*\[([^\]]+)\]")


class FlightError(Exception):
    """The scenario could not continue (not a failed check)."""


@dataclass
class Pose2D:
    """Horizontal pose in the Gazebo world frame (ENU: x east, y north)."""
    x: float
    y: float
    yaw: float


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
    """MAVLink connection to SITL with the vehicle and ARC state seen so far.

    events holds the time (s since start) of the scenario milestones that the checks use:
    "armed", "land" (LAND mode set) and "end" (disarmed after landing, or the landing timeout).
    """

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
        self.events: Dict[str, float] = {}
        self.landed: bool = False
        # Autopilot parameter values received in PARAM_VALUE, by name.
        self.param_values: Dict[str, float] = {}

    def now(self) -> float:
        return time.monotonic() - self.start_time

    def log(self, text: str) -> None:
        print(f"[{self.now():6.1f}] {text}", flush=True)

    def mark(self, event: str) -> None:
        self.events[event] = self.now()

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
        elif msg_type == "PARAM_VALUE" and compid == AUTOPILOT_COMPID:
            self.param_values[message.param_id] = message.param_value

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

    def get_param(self, name: str, timeout_s: float = 5.0) -> Optional[float]:
        """Reads an autopilot parameter; None if the autopilot has no parameter of that name
        (it does not answer the request then)."""
        self.param_values.pop(name, None)
        end: float = time.monotonic() + timeout_s
        while time.monotonic() < end:
            self.mav.mav.param_request_read_send(AUTOPILOT_SYSID, AUTOPILOT_COMPID, name.encode(), -1)
            self.pump(1.0)
            if name in self.param_values:
                return self.param_values[name]
        return None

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
