"""Scenario checks: each function is one check type of the scenario file.

A check is called after the steps with the scenario context and the parameters from the file
as keyword arguments, e.g. "landing_error: {max_m: 0.3}" calls landing_error(context, max_m=0.3).
It returns the result and the detail printed next to it. To add a check type, write a function
with the @check("name") decorator.

Time windows used by the checks (events recorded by the steps):
  flight   from arming (arm step) to the disarm after landing (land step)
  descent  from LAND to the disarm
"""

import math
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

from flight import ARC_COMPID, AUTOPILOT_COMPID, Flight, Pose2D, gz_pose, target_world_pose
from steps import ScenarioContext


@dataclass
class CheckResult:
    name: str
    passed: bool
    detail: str


CHECKS: Dict[str, Callable[..., Tuple[bool, str]]] = {}


def check(name: str) -> Callable[[Callable[..., Tuple[bool, str]]], Callable[..., Tuple[bool, str]]]:
    def register(function: Callable[..., Tuple[bool, str]]) -> Callable[..., Tuple[bool, str]]:
        CHECKS[name] = function
        return function
    return register


class MissingEvent(Exception):
    """The scenario has no step that records the event the check needs."""


def window(flight: Flight, name: str) -> Tuple[float, float]:
    start_event: str = {"flight": "armed", "descent": "land"}[name]
    if start_event not in flight.events or "end" not in flight.events:
        raise MissingEvent(f"needs the '{name}' window: the scenario must have the arm and land steps")
    return flight.events[start_event], flight.events["end"]


def first_text(flight: Flight, window_name: str, compid: int, prefix: str) -> Optional[Tuple[float, int, str]]:
    start, end = window(flight, window_name)
    return next((entry for entry in flight.texts_between(start, end)
                 if entry[1] == compid and entry[2].startswith(prefix)), None)


@check("precland_target_found")
def precland_target_found(context: ScenarioContext) -> Tuple[bool, str]:
    """ArduPilot precision landing acquired the ARC target while armed."""
    found = first_text(context.flight, "flight", AUTOPILOT_COMPID, "PrecLand: Target Found")
    if found is None:
        return False, "no 'PrecLand: Target Found' while armed"
    return True, f"at {found[0] - context.flight.events['armed']:.1f} s after arming"


@check("arc_active")
def arc_active(context: ScenarioContext) -> Tuple[bool, str]:
    """The ARC reported ARC:ACTIVE while armed."""
    active = first_text(context.flight, "flight", ARC_COMPID, "ARC:ACTIVE")
    if active is None:
        return False, "not reported while armed"
    return True, f"at {active[0] - context.flight.events['armed']:.1f} s after arming"


@check("no_arc_error")
def no_arc_error(context: ScenarioContext) -> Tuple[bool, str]:
    """The ARC reported no ARC:ERROR while armed."""
    start, end = window(context.flight, "flight")
    errors: List[str] = [entry[2] for entry in context.flight.texts_between(start, end)
                         if entry[1] == ARC_COMPID and entry[2].startswith("ARC:ERROR")]
    return not errors, ", ".join(errors) if errors else "none"


@check("target_not_lost")
def target_not_lost(context: ScenarioContext) -> Tuple[bool, str]:
    """ArduPilot did not report "PrecLand: Target Lost" during the descent."""
    lost = first_text(context.flight, "descent", AUTOPILOT_COMPID, "PrecLand: Target Lost")
    if lost is not None:
        return False, f"lost at {lost[0] - context.flight.events['land']:.1f} s after LAND"
    return True, "not lost"


@check("landing_target_rate")
def landing_target_rate(context: ScenarioContext, min_hz: float) -> Tuple[bool, str]:
    """Average LANDING_TARGET rate from the ARC during the descent is at least min_hz."""
    start, end = window(context.flight, "descent")
    duration_s: float = max(end - start, 1e-3)
    count: int = sum(1 for entry in context.flight.landing_targets if start <= entry[0] <= end)
    rate_hz: float = count / duration_s
    return rate_hz >= min_hz, f"{rate_hz:.1f} Hz ({count} in {duration_s:.1f} s), minimum {min_hz:.1f} Hz"


@check("landed")
def landed(context: ScenarioContext) -> Tuple[bool, str]:
    """The drone disarmed after LAND within the timeout of the land step."""
    start, end = window(context.flight, "descent")
    if context.flight.landed:
        return True, f"{end - start:.1f} s after LAND"
    return False, f"still armed {end - start:.0f} s after LAND"


@check("landing_error")
def landing_error(context: ScenarioContext, max_m: float) -> Tuple[bool, str]:
    """Horizontal distance between the landed drone and the target in Gazebo is at most max_m."""
    if not context.flight.landed:
        return False, "not landed"
    drone: Pose2D = gz_pose(context.drone_model)
    target: Pose2D = target_world_pose(context.target_model, context.target_link)
    error_m: float = math.hypot(drone.x - target.x, drone.y - target.y)
    detail: str = f"{error_m:.2f} m (N {drone.y - target.y:+.2f} E {drone.x - target.x:+.2f}), maximum {max_m:.2f} m"
    if context.flight.landing_targets:
        last: Tuple[float, float, float] = context.flight.landing_targets[-1]
        detail += f"; last LANDING_TARGET x {last[1]:.2f} y {last[2]:.2f} m"
    return error_m <= max_m, detail


def run_check(context: ScenarioContext, name: str, params: Dict[str, object]) -> CheckResult:
    try:
        passed, detail = CHECKS[name](context, **params)
    except MissingEvent as error:
        passed, detail = False, str(error)
    return CheckResult(name, passed, detail)
