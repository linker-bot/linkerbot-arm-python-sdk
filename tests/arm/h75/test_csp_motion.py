"""Host joint planning and lifecycle, with real SDK streaming and fake CAN."""

import threading
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import pytest

from linkerbot_arm import ControlMode, Pose, StateError, ValidationError
from linkerbot_arm.arm.h75._joint_trajectory import plan_joint
from tests.arm.h75.test_h75 import arm as arm
from tests.arm.h75.test_h75 import configure, frames

LIMITS = dict(max_velocity=0.12, acceleration=0.3, deceleration=0.07)
POSE = Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0)


def csp(arm):
    arm.set_control_mode(ControlMode.CSP)
    arm.enable()
    arm._can_dispatcher.sent.clear()


def test_synchronized_profile_respects_per_joint_speed_and_both_ramps(arm):
    target = [0.15, -0.08, 0, 0.03, -0.005, 0.12, 0]
    speed = [0.12, 0.035, 0.1, 0.06, 0.03, 0.08, 0.1]
    accel = [0.3, 0.12, 0.2, 0.2, 0.08, 0.2, 0.2]
    decel = [0.07, 0.03, 0.2, 0.06, 0.02, 0.05, 0.2]
    points = np.asarray(
        list(
            plan_joint(
                arm, target, max_velocity=speed, acceleration=accel, deceleration=decel
            )
        )
    )
    np.testing.assert_allclose(points[-1], target, atol=0)
    moving = np.nonzero(target)[0]
    progress = points[:, moving] / np.asarray(target)[moving]
    np.testing.assert_allclose(
        progress, np.repeat(progress[:, :1], len(moving), axis=1), atol=1e-12
    )
    assert np.all(np.diff(progress[:, 0]) > 0)
    velocities = np.diff(np.vstack([np.zeros(7), points, points[-1]]), axis=0) / 0.01
    accelerations = np.diff(np.vstack([np.zeros(7), velocities]), axis=0) / 0.01
    assert np.all(np.max(np.abs(velocities), axis=0) <= np.asarray(speed) + 1e-9)
    signed = accelerations * np.sign(target)
    assert np.all(np.max(signed, axis=0) <= np.asarray(accel) + 1e-9)
    assert np.all(-np.min(signed, axis=0) <= np.asarray(decel) + 1e-9)
    assert np.all(points[:, [2, 6]] == 0)


@pytest.mark.parametrize("method", ["move_j", "move_p"])
def test_inline_csp_limits_do_not_access_or_write_pp_profiles(arm, monkeypatch, method):
    csp(arm)
    arm.inverse_kinematics = lambda *a, **k: [0.006] * 7

    def forbidden(*a, **k):
        pytest.fail("CSP inline planning must not access PP parameters")

    for name in (
        "get_control_velocities",
        "get_control_acceleration",
        "get_control_decelerations",
        "set_velocities",
        "set_accelerations",
        "set_decelerations",
    ):
        monkeypatch.setattr(arm, name, forbidden)
    target = [0.006] * 7 if method == "move_j" else POSE
    getattr(arm, method)(target, **LIMITS)
    assert len(frames(arm)) > 7
    assert all(data[0] == 0x0A for _, data in frames(arm))
    np.testing.assert_allclose(arm.get_control_angles(), [0.006] * 7, atol=1e-8)
    assert not arm.is_moving()


@pytest.mark.parametrize(
    "value", [0, -1, float("nan"), float("inf"), True, [0.1] * 6, [0.1] * 6 + [0]]
)
def test_invalid_csp_limits_fail_before_any_position(arm, value):
    csp(arm)
    with pytest.raises(ValidationError):
        arm.move_j([0.01] * 7, **{**LIMITS, "max_velocity": value})
    assert not frames(arm)
    assert not arm.is_moving()


def test_csp_uses_cached_limits_when_no_inline_values_supplied(arm, monkeypatch):
    configure(arm, ControlMode.CSP)
    captured = []
    monkeypatch.setattr(
        "linkerbot_arm.arm.h75.h75.stream_positions",
        lambda a, points, **k: captured.extend(points),
    )
    arm.move_j([0.001] * 7)
    assert len(captured) > 1
    np.testing.assert_allclose(captured[-1], [0.001] * 7)
    assert not frames(arm)


def test_async_reserves_stream_and_stop_prevents_later_targets(arm, monkeypatch):
    csp(arm)
    entered = threading.Event()
    release = threading.Event()
    # Pause at a cancellable stream wait, outside the target-admission lock.
    wait = arm._motion_timer._wait_cancelled

    def paused(seconds):
        if seconds > 0 and not entered.is_set():
            entered.set()
            assert release.wait(2)
        return wait(seconds)

    monkeypatch.setattr(arm._motion_timer, "_wait_cancelled", paused)
    arm.move_j([0.1] * 7, blocking=False, **LIMITS)
    assert entered.wait(1)
    assert arm.is_moving()
    try:
        with pytest.raises(StateError, match="moving"):
            arm.move_j([0.02] * 7, **LIMITS)
        with pytest.raises(StateError):
            arm.set_control_mode(ControlMode.PP)
        arm.emergency_stop()
        stopped = frames(arm)
    finally:
        release.set()
    arm.wait_motion_done()
    assert frames(arm) == stopped
    assert not arm.is_moving()


def test_async_delivery_error_is_reported_by_wait(arm, monkeypatch):
    csp(arm)

    def fail(*a, **k):
        raise RuntimeError("delivery failed")

    monkeypatch.setattr(arm, "_set_angles", fail)
    arm.move_j([0.01] * 7, blocking=False, **LIMITS)
    with pytest.raises(RuntimeError, match="delivery failed"):
        arm.wait_motion_done()
    assert not arm.is_moving()


def test_stop_during_csp_ik_prevents_every_late_target(arm):
    csp(arm)
    entered = threading.Event()
    release = threading.Event()

    def solve(*a, **k):
        entered.set()
        assert release.wait(2)
        return [0.1] * 7

    arm.inverse_kinematics = solve
    arm.move_p(POSE, blocking=False, **LIMITS)
    assert entered.wait(1)
    try:
        arm.emergency_stop()
        stopped = frames(arm)
        assert arm.is_moving()
    finally:
        release.set()
    arm.wait_motion_done()
    assert frames(arm) == stopped


def test_csp_stream_pacing_does_not_catch_up_after_delay(arm, monkeypatch):
    csp(arm)
    times = []
    original = arm._set_angles

    def send(q, **kwargs):
        times.append(time.perf_counter())
        original(q, **kwargs)
        if len(times) == 2:
            time.sleep(0.035)

    monkeypatch.setattr(arm, "_set_angles", send)
    arm.move_j([0.001] * 7, **LIMITS)
    assert len(times) > 3
    assert min(np.diff(times)) >= 0.009


def test_csp_zero_displacement_sends_no_jump(arm):
    csp(arm)
    arm.move_j([0] * 7, **LIMITS)
    assert not frames(arm)


def test_explicit_acceleration_is_also_the_default_braking_limit(arm):
    csp(arm)
    arm.move_j([0.001] * 7, max_velocity=0.1, acceleration=0.2)
    assert all(data[0] == 0x0A for _, data in frames(arm))


def test_close_waits_for_csp_ik_cleanup(arm, monkeypatch):
    csp(arm)
    entered = threading.Event()
    release = threading.Event()
    closing = threading.Event()
    arm._can_dispatcher.stop = lambda: None
    wait = arm._motion_timer._wait_worker_done

    def watched(**kwargs):
        closing.set()
        return wait(**kwargs)

    monkeypatch.setattr(arm._motion_timer, "_wait_worker_done", watched)

    # This test owns IK cleanup, not a wall-clock deadline for a long move.
    def solve(*a, **k):
        entered.set()
        assert release.wait(2)
        return [0.001] * 7

    arm.inverse_kinematics = solve
    arm.move_p(POSE, blocking=False, **LIMITS)
    assert entered.wait(1)
    with ThreadPoolExecutor() as pool:
        closer = pool.submit(arm.close)
        try:
            assert closing.wait(1)
            assert not closer.done()
        finally:
            release.set()
        closer.result(2)
    assert not arm.is_moving()
    assert arm._resources_closed
