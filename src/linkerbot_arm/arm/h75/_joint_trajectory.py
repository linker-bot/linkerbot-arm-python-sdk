"""Synchronized rest-to-rest CSP points, with no drive profile writes."""

import math

from linkerbot_arm.arm.common._motion import validate_target
from linkerbot_arm.arm.common._stream import WAYPOINT_INTERVAL
from linkerbot_arm.exceptions import StateError, ValidationError


def joint_profiles(arm, *, max_velocity=None, acceleration=None, deceleration=None):
    """Resolve and validate host limits without writing drive registers."""
    count = len(arm._motors)
    if deceleration is None and acceleration is not None:
        deceleration = acceleration
    profiles = []
    for name, supplied, read, attr in (
        ("max_velocity", max_velocity, arm.get_control_velocities, "max_velocity"),
        (
            "acceleration",
            acceleration,
            arm.get_control_acceleration,
            "max_acceleration",
        ),
        (
            "deceleration",
            deceleration,
            arm.get_control_decelerations,
            "max_acceleration",
        ),
    ):
        values = read() if supplied is None else supplied
        try:
            values = (
                [values] * count if isinstance(values, (int, float)) else list(values)
            )
        except TypeError as error:
            raise ValidationError(f"{name} must be a scalar or seven values") from error
        if len(values) != count or any(
            isinstance(v, bool)
            or not isinstance(v, (int, float))
            or not math.isfinite(v)
            or not 0 < v <= getattr(m.config, attr)
            for v, m in zip(values, arm._motors)
        ):
            raise ValidationError(
                f"{name} requires seven finite positive values within motor configuration bounds"
            )
        profiles.append(values)
    return profiles


def prepare_joint(
    arm, target, *, max_velocity=None, acceleration=None, deceleration=None
):
    """Capture the last accepted command and limits for one owned trajectory."""
    validate_target(arm, target)
    # Feedback can lag a completed command stream. Starting from that feedback
    # would jump the next command backwards, especially on a repeated move.
    start = arm.get_control_angles()
    validate_target(arm, start)
    profiles = joint_profiles(
        arm,
        max_velocity=max_velocity,
        acceleration=acceleration,
        deceleration=deceleration,
    )
    delta = [goal - position for position, goal in zip(start, target)]
    moving = [i for i, value in enumerate(delta) if value != 0]
    if not moving:
        return start, profiles, iter(())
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
            if arm._motion_timer._wait_cancelled(0):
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

    return start, profiles, points()


def plan_joint(arm, target, *, max_velocity=None, acceleration=None, deceleration=None):
    """Return nominal synchronized points; execution also checks real timing."""
    return prepare_joint(
        arm,
        target,
        max_velocity=max_velocity,
        acceleration=acceleration,
        deceleration=deceleration,
    )[2]
