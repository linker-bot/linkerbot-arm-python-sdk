"""Validate a whole Cartesian line and retime it with one shared time scale."""

import math

from linkerbot_arm.arm.common._motion import trapezoidal_duration
from linkerbot_arm.arm.common._stream import WAYPOINT_INTERVAL, plan_linear
from linkerbot_arm.exceptions import ValidationError

MAX_LINEAR_WAYPOINTS = 100_000


class LinearPlanningError(ValidationError):
    """Rejected before any position target or drive parameter is written."""


def _peaks(start, waypoints):
    # Include the initial and terminal rest conditions. Reversal must satisfy
    # both acceleration and braking bounds, rather than resetting velocity.
    peaks = [[0.0] * len(start) for _ in range(3)]
    previous = [0.0] * len(start)
    position = start
    for target in [*waypoints, waypoints[-1]]:
        following = [
            (goal - initial) / WAYPOINT_INTERVAL
            for goal, initial in zip(target, position)
        ]
        for i, (old, new) in enumerate(zip(previous, following)):
            change = abs(new - old) / WAYPOINT_INTERVAL
            reversing = old * new < 0
            speeding = abs(new) > abs(old)
            peaks[0][i] = max(peaks[0][i], abs(new))
            if speeding or reversing:
                peaks[1][i] = max(peaks[1][i], change)
            if not speeding or reversing:
                peaks[2][i] = max(peaks[2][i], change)
        position, previous = target, following
    return peaks


def plan_bounded_linear(
    arm, current_pose, current_angles, target_pose, *, profiles, **requested
):
    from scipy.spatial.transform import Rotation

    distance = math.dist(current_pose.to_list()[:3], target_pose.to_list()[:3])
    start_rotation = Rotation.from_euler(
        "zyx", [current_pose.rz, current_pose.ry, current_pose.rx]
    )
    end_rotation = Rotation.from_euler(
        "zyx", [target_pose.rz, target_pose.ry, target_pose.rx]
    )
    angle = (start_rotation.inv() * end_rotation).magnitude()
    duration = max(
        trapezoidal_duration(
            distance, requested["max_velocity"], requested["acceleration"]
        ),
        trapezoidal_duration(
            angle, requested["max_angular_velocity"], requested["angular_acceleration"]
        ),
    )
    scale = 1.0
    for _ in range(8):
        if arm._motion_timer._wait_cancelled(0):
            return [], None
        # A discontinuous IK branch must not grow into an unbounded allocation
        # while retiming. Reject the request before constructing pose samples.
        if (
            not math.isfinite(duration * scale)
            or duration * scale / WAYPOINT_INTERVAL > MAX_LINEAR_WAYPOINTS
        ):
            raise LinearPlanningError(
                "MoveL exceeds the 100000-waypoint planning capacity; no targets sent"
            )
        effective = {
            name: value / scale ** (2 if "acceleration" in name else 1)
            for name, value in requested.items()
        }
        # Tighten with the sampling displacement and start-up acceleration.
        # Point-to-point IK keeps its original 0.1 mm default tolerance.
        tolerance = max(
            1e-12,
            min(
                1e-8,
                effective["acceleration"] * WAYPOINT_INTERVAL**2 * 1e-4,
                effective["angular_acceleration"] * WAYPOINT_INTERVAL**2 * 1e-4,
            ),
        )
        waypoints = plan_linear(
            arm,
            current_pose,
            current_angles,
            target_pose,
            ik_tolerance=tolerance,
            **effective,
        )
        if not waypoints or arm._motion_timer._wait_cancelled(0):
            return [], None
        peaks = _peaks(current_angles, waypoints)
        ratio = (
            1.0
            if profiles is None
            else max(
                max(peak / bound for peak, bound in zip(peaks[0], profiles[0])),
                math.sqrt(
                    max(peak / bound for peak, bound in zip(peaks[1], profiles[1]))
                ),
                math.sqrt(
                    max(peak / bound for peak, bound in zip(peaks[2], profiles[2]))
                ),
            )
        )
        if ratio <= 1 + 1e-8:
            return waypoints, {
                "time_scale": scale,
                "duration_s": (len(waypoints) + 1) * WAYPOINT_INTERVAL,
                "waypoints": len(waypoints),
                "requested_velocity": requested["max_velocity"],
                "planned_velocity": min(
                    effective["max_velocity"],
                    math.sqrt(distance * effective["acceleration"]),
                ),
                "planned_angular_velocity": min(
                    effective["max_angular_velocity"],
                    math.sqrt(angle * effective["angular_acceleration"]),
                ),
                "peak_joint_velocity": peaks[0],
                "peak_joint_acceleration": peaks[1],
                "peak_joint_deceleration": peaks[2],
                "joint_limits_applied": profiles is not None,
            }
        if not math.isfinite(ratio):
            break
        scale *= max(1.02, ratio * 1.02)
    raise LinearPlanningError(
        "MoveL cannot satisfy joint velocity/acceleration/deceleration limits; no targets sent"
    )
