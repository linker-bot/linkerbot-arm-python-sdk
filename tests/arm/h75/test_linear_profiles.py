"""Wire-level PP point commands and bounded line planning; physical CAN forbidden."""

import math
from types import SimpleNamespace

import pytest

from linkerbot_arm import ControlMode, Pose, ValidationError
from linkerbot_arm.arm.h75 import H75MotorConfig
from linkerbot_arm.arm.h75._linear_trajectory import LinearPlanningError
from tests.arm.h75.test_h75 import arm as arm
from tests.arm.h75.test_h75 import configure, frames


@pytest.mark.parametrize("command", ["move_j", "move_p"])
def test_pp_points_send_one_target_per_joint_and_keep_profiles(arm, command):
    configure(arm)
    saved = (
        arm.get_control_velocities(),
        arm.get_control_acceleration(),
        arm.get_control_decelerations(),
    )
    arm.inverse_kinematics = lambda *a, **k: [0.01] * 7
    target = (
        [0.01] * 7 if command == "move_j" else Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0)
    )
    getattr(arm, command)(target, blocking=False)
    assert frames(arm) == [
        (mid, bytes([0x0A]) + arm._motors[mid - 61]._encode_angle(0.01))
        for mid in range(61, 68)
    ]
    assert saved == (
        arm.get_control_velocities(),
        arm.get_control_acceleration(),
        arm.get_control_decelerations(),
    )


@pytest.mark.parametrize("mode", [ControlMode.PP, ControlMode.CSP])
def test_whole_line_retiming_satisfies_independent_joint_braking(
    arm, monkeypatch, mode
):
    configure(arm, mode)
    arm.set_velocities([0.025] * 7)
    arm.set_accelerations([0.04] * 7)
    arm.set_decelerations([0.01] * 7)
    arm._can_dispatcher.sent.clear()

    def plan(*args, **kwargs):
        steps = math.ceil(0.2 / kwargs["max_velocity"])
        for i in range(1, steps + 1):
            u = i / steps
            progress = 10 * u**3 - 15 * u**4 + 6 * u**5
            yield SimpleNamespace(angles=[0.02 * progress] * 7)

    arm._kx.plan_move_l = plan
    points = []
    monkeypatch.setattr(
        "linkerbot_arm.arm.h75.h75.stream_positions", lambda a, p, **k: points.extend(p)
    )
    arm.move_l(
        Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0),
        joint_max_velocity=0.025,
        joint_acceleration=0.04,
        joint_deceleration=0.01,
    )
    info = arm.get_last_move_l_plan()
    assert info["time_scale"] > 1
    assert max(info["peak_joint_velocity"]) <= 0.025 + 1e-8
    assert max(info["peak_joint_acceleration"]) <= 0.04 + 1e-8
    assert max(info["peak_joint_deceleration"]) <= 0.01 + 1e-8
    assert points[-1] == pytest.approx([0.02] * 7)
    assert not frames(arm)


def test_unretimable_jump_rejected_without_positions_or_profile_writes(arm):
    configure(arm)
    arm._kx.plan_move_l = lambda *a, **k: [SimpleNamespace(angles=[0.1] * 7)]
    with pytest.raises(LinearPlanningError, match="no targets sent"):
        arm.move_l(Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0))
    assert not frames(arm)
    assert arm.get_last_move_l_plan() is None


@pytest.mark.parametrize("value", [True, float("nan"), 0, -1, [1] * 6])
def test_invalid_joint_limits_rejected_before_plan_or_delivery(arm, value):
    configure(arm)

    def unexpected(*a, **k):
        pytest.fail("invalid limits must not reach IK")

    arm._kx.plan_move_l = unexpected
    with pytest.raises(ValidationError):
        arm.move_l(Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0), joint_max_velocity=value)
    assert not frames(arm)


def test_csp_explicit_joint_limits_do_not_need_drive_cache(arm):
    arm.set_control_mode(ControlMode.CSP)
    arm.enable()
    arm._can_dispatcher.sent.clear()
    arm.move_l(
        Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0),
        joint_max_velocity=0.02,
        joint_acceleration=0.1,
        joint_deceleration=0.1,
    )
    assert len(frames(arm)) == 7
    assert all(payload[0] == 0x0A for _, payload in frames(arm))
    assert arm.get_last_move_l_plan()["joint_limits_applied"]


def test_velocity_boundary_matches_pp_and_csp(arm):
    limit = H75MotorConfig().max_velocity
    arm.set_velocities([limit] * 7)
    assert frames(arm) == [(mid, b"\x1f\x01\x00\x00\x00") for mid in range(61, 68)]
    arm._can_dispatcher.sent.clear()
    with pytest.raises(ValidationError, match="outside"):
        arm.set_velocities([limit] * 6 + [math.radians(120)])
    assert not frames(arm)

    arm.set_control_mode(ControlMode.CSP)
    arm.enable()
    arm._can_dispatcher.sent.clear()
    with pytest.raises(ValidationError, match="max_velocity"):
        arm.move_j([0.001] * 7, max_velocity=math.radians(120), acceleration=1.0)
    assert not frames(arm)
    arm.move_j([0.001] * 7, max_velocity=limit, acceleration=1.0)
    assert frames(arm)
    assert all(payload[0] == 0x0A for _, payload in frames(arm))


def test_csp_line_uses_per_joint_velocity_caps_without_drive_profile(arm):
    arm.set_control_mode(ControlMode.CSP)
    arm.enable()
    arm._can_dispatcher.sent.clear()
    # Use a stricter cap for just one axis; the entire Cartesian line retimes.
    arm._motors[2].config = H75MotorConfig(gear_ratio=200.0)
    limit = arm._motors[2].config.max_velocity

    def plan(*args, **kwargs):
        steps = math.ceil(0.3 / kwargs["max_velocity"])
        for i in range(1, steps + 1):
            yield SimpleNamespace(angles=[0.09 * i / steps] * 7)

    arm._kx.plan_move_l = plan
    arm.move_l(Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0))
    summary = arm.get_last_move_l_plan()
    assert summary["time_scale"] > 1
    assert max(summary["peak_joint_velocity"]) <= limit
    assert arm.get_control_angles() == pytest.approx([0.09] * 7)
    assert all(payload[0] == 0x0A for _, payload in frames(arm))
    assert all(m._control_velocity is None for m in arm._motors)


def test_pp_host_limits_cannot_raise_drive_limits(arm, monkeypatch):
    configure(arm)
    arm._kx.plan_move_l = lambda *a, **k: [SimpleNamespace(angles=[0.00002] * 7)]
    monkeypatch.setattr(
        "linkerbot_arm.arm.h75.h75.stream_positions", lambda *a, **k: None
    )
    with pytest.raises(LinearPlanningError):
        # One-step acceleration = 0.2 rad/s², above cached 0.15 even though
        # the supplied host acceleration permits it. Drive limits still win.
        arm.move_l(
            Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0),
            joint_max_velocity=1,
            joint_acceleration=1,
            joint_deceleration=1,
        )
    assert not frames(arm)


def test_planning_capacity_rejected_before_ik_allocation(arm):
    configure(arm)

    def unexpected(*args, **kwargs):
        pytest.fail("oversized plan must not allocate poses")

    arm._kx.plan_move_l = unexpected
    with pytest.raises(LinearPlanningError, match="planning capacity"):
        arm.move_l(Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0), max_velocity=1e-8)
    assert not frames(arm)


def test_cancel_during_retiming_does_not_publish_or_send_partial_plan(arm):
    configure(arm)

    def cancelled_plan(*args, **kwargs):
        arm._motion_timer.cancel()
        yield SimpleNamespace(angles=[0.01] * 7)

    arm._kx.plan_move_l = cancelled_plan
    arm.move_l(Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0))
    assert not frames(arm)
    assert arm.get_last_move_l_plan() is None
