"""Synchronized rest-to-rest CSP points, with no drive profile writes."""

import math

from linkerbot_arm.arm.common._joint_trajectory import plan_synchronized_joints
from linkerbot_arm.arm.common._motion import validate_target
from linkerbot_arm.exceptions import ValidationError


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
    return (
        start,
        profiles,
        plan_synchronized_joints(
            start,
            target,
            profiles,
            cancelled=lambda: arm._motion_timer._wait_cancelled(0),
        ),
    )


def plan_joint(arm, target, *, max_velocity=None, acceleration=None, deceleration=None):
    """Return nominal synchronized points; execution also checks real timing."""
    return prepare_joint(
        arm,
        target,
        max_velocity=max_velocity,
        acceleration=acceleration,
        deceleration=deceleration,
    )[2]
