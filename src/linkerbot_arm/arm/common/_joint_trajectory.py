"""Synchronized rest-to-rest position waypoints shared by CSP arms."""

import math

from linkerbot_arm.arm.common._stream import WAYPOINT_INTERVAL
from linkerbot_arm.exceptions import StateError


def plan_synchronized_joints(start, target, profiles, *, cancelled):
    """Interpolate validated positions under one scalar velocity profile."""
    delta = [goal - position for position, goal in zip(start, target)]
    moving = [i for i, value in enumerate(delta) if value != 0]
    if not moving:
        return iter(())
    # One scalar progress synchronizes every joint, including distinct braking.
    speed, accel, decel = (
        min(values[i] / abs(delta[i]) for i in moving) for values in profiles
    )
    if any(not math.isfinite(value) or value <= 0 for value in (speed, accel, decel)):
        raise StateError("CSP joint profile cannot be represented with finite rates")
    peak = min(speed, math.sqrt(2 / (1 / accel + 1 / decel)))
    if peak <= 0:
        raise StateError("CSP joint profile is below numeric resolution")
    ta, td = peak / accel, peak / decel
    cruise = max(0.0, (1 - peak * (ta + td) / 2) / peak)
    duration = ta + cruise + td
    if not math.isfinite(duration):
        raise StateError("CSP joint motion duration must be finite")
    steps = max(1, math.ceil(duration / WAYPOINT_INTERVAL))

    def points():
        for step in range(1, steps + 1):
            if cancelled():
                return
            t = duration * step / steps
            if step == steps:
                yield list(target)
            else:
                if t <= ta:
                    progress = accel * t * t / 2
                elif t <= ta + cruise:
                    progress = peak * (t - ta / 2)
                else:
                    progress = 1 - decel * (duration - t) ** 2 / 2
                yield [
                    position + change * progress
                    for position, change in zip(start, delta)
                ]

    return points()
