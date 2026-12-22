"""Scenario steps: each function is one step type of the scenario file.

A step is called with the scenario context and the parameters from the file as keyword
arguments, e.g. "- takeoff: {alt: 10}" calls takeoff(context, alt=10). A step raises
FlightError when the scenario cannot continue. To add a step type, write a function with
the @step("name") decorator.
"""

from dataclasses import dataclass
from typing import Callable, Dict, Optional

from pymavlink import mavutil

from flight import Flight, FlightError

# ArduCopter flight mode name -> custom mode number (GUIDED, LAND, LOITER, ...).
# pymavlink maps the other way: number -> name.
COPTER_MODES: Dict[str, int] = {name: number for number, name in mavutil.mode_mapping_acm.items()}


@dataclass
class ScenarioContext:
    """State shared by the steps and the checks of one scenario run."""
    flight: Flight
    drone_model: str
    target_model: str
    target_link: str
    # Target position in NED (m) relative to the start point of the drone (the EKF origin).
    target_north: float
    target_east: float
    # Altitude of the last takeoff or goto, used by goto when no altitude is given.
    alt_m: float = 0.0


STEPS: Dict[str, Callable[..., None]] = {}


def step(name: str) -> Callable[[Callable[..., None]], Callable[..., None]]:
    def register(function: Callable[..., None]) -> Callable[..., None]:
        STEPS[name] = function
        return function
    return register


def mode_number(mode: str) -> int:
    if mode not in COPTER_MODES:
        raise FlightError(f"unknown flight mode '{mode}', known: {', '.join(sorted(COPTER_MODES))}")
    return COPTER_MODES[mode]


@step("arm")
def arm(context: ScenarioContext, mode: str = "GUIDED", timeout: float = 180.0) -> None:
    """Sets the mode and arms, repeated every 2 s: both are refused until the EKF uses GPS
    (about 40 s after the start of SITL)."""
    flight: Flight = context.flight
    custom_mode: int = mode_number(mode)
    flight.log(f"waiting for {mode} and arming")
    end: float = flight.now() + timeout
    while not flight.armed:
        if flight.now() >= end:
            raise FlightError(f"not armed after {timeout:.0f} s")
        flight.set_mode(custom_mode)
        flight.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        flight.pump(2.0)
    flight.mark("armed")
    flight.log("armed")


@step("takeoff")
def takeoff(context: ScenarioContext, alt: float, timeout: float = 60.0) -> None:
    """Takes off to alt (m above the start point) in GUIDED and waits for 95% of it."""
    flight: Flight = context.flight
    flight.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)
    flight.wait_until(lambda: flight.relative_alt_m >= 0.95 * alt, timeout, f"takeoff to {alt:.0f} m")
    context.alt_m = alt
    flight.log(f"at {flight.relative_alt_m:.1f} m")


@step("goto")
def goto(context: ScenarioContext, north: float = 0.0, east: float = 0.0, relative_to: str = "target",
         alt: Optional[float] = None, tolerance: float = 0.5, timeout: float = 60.0) -> None:
    """Flies in GUIDED to north/east (m) from the target or from the start point ("home") and
    waits until within tolerance (m) horizontally. Altitude: alt or the last one."""
    flight: Flight = context.flight
    if relative_to == "target":
        goal_north: float = context.target_north + north
        goal_east: float = context.target_east + east
    elif relative_to == "home":
        goal_north = north
        goal_east = east
    else:
        raise FlightError(f"goto: relative_to must be 'target' or 'home', not '{relative_to}'")
    if alt is not None:
        context.alt_m = alt
    flight.log(f"flying to N {goal_north:.2f} E {goal_east:.2f} at {context.alt_m:.1f} m")
    flight.go_to(goal_north, goal_east, context.alt_m)
    flight.wait_until(lambda: flight.distance_to(goal_north, goal_east) <= tolerance, timeout,
                      f"reaching N {goal_north:.2f} E {goal_east:.2f}")


@step("hover")
def hover(context: ScenarioContext, time: float) -> None:
    """Stays in the current mode for time (s)."""
    context.flight.log(f"hovering {time:.0f} s")
    context.flight.pump(time)


@step("land")
def land(context: ScenarioContext, timeout: float = 120.0) -> None:
    """Switches to LAND and waits for the disarm. Not landing within timeout (s) is a failed
    "landed" check, not an error: the checks still run."""
    flight: Flight = context.flight
    flight.set_mode(mode_number("LAND"))
    flight.mark("land")
    flight.log("LAND")
    try:
        flight.wait_until(lambda: not flight.armed, timeout, "disarm after landing")
        flight.landed = True
        flight.log("landed and disarmed")
    except FlightError as error:
        flight.log(str(error))
    flight.mark("end")
