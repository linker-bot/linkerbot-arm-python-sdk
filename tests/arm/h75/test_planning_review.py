"""Regression cases found while isolating and reviewing H75 motion planning."""

import threading
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

import pytest

from linkerbot_arm import ControlMode, Pose, StateError, ValidationError
from linkerbot_arm.arm.h75._joint_trajectory import plan_joint
from tests.arm.h75.test_csp_speed_audit import (
    PROFILE,
    TARGET,
    assert_profile,
)
from tests.arm.h75.test_csp_speed_audit import rig as rig
from tests.arm.h75.test_h75 import arm as arm
from tests.arm.h75.test_h75 import configure, frames
from tests.test_motion_batches import QueuedDispatcher


@pytest.mark.parametrize("method", ["move_j", "move_p"])
def test_slow_synchronous_submission_uses_admission_timestamp(rig, monkeypatch, method):
    robot, clock, samples, _ = rig
    robot.inverse_kinematics = lambda *a, **k: TARGET[:]
    send = robot._set_angles

    def slow(q, **kwargs):
        send(q, **kwargs)
        if len(samples) == 20:
            clock[0] += 0.2  # Work after acceptance must not move its timestamp.

    monkeypatch.setattr(robot, "_set_angles", slow)
    argument = TARGET if method == "move_j" else Pose.from_list([0] * 6)
    getattr(robot, method)(argument, **PROFILE)
    assert_profile(samples, [0] * 7, 0, clock[0])


@pytest.mark.parametrize("mode", [ControlMode.PP, ControlMode.CSP])
def test_movel_waits_for_real_batch_delivery_and_checks_runtime_profile(
    rig, monkeypatch, mode
):
    robot, clock, samples, advance = rig
    if mode == ControlMode.PP:
        configure(robot)
        robot.set_velocities([0.12] * 7)
        robot.set_accelerations([0.3] * 7)
        robot.set_decelerations([0.07] * 7)
    robot._kx.plan_move_l = lambda *a, **k: (
        SimpleNamespace(angles=q) for q in plan_joint(robot, TARGET, **PROFILE)
    )
    dispatcher = QueuedDispatcher(capacity=7, clock=lambda: clock[0])
    robot._can_dispatcher = dispatcher
    for motor in robot._motors:
        motor._dispatcher = dispatcher
    maximum = 0
    paused = False

    def deliver(seconds):
        nonlocal maximum, paused
        if seconds and len(samples) == 20 and not paused:
            clock[0] += 0.2
            paused = True
        result = advance(seconds)
        maximum = max(maximum, dispatcher._tx.get_health().pending_fifo)
        if clock[0] >= 0.2:
            dispatcher._tx.drain()
        return result

    monkeypatch.setattr(robot._motion_timer, "_wait_cancelled", deliver)
    try:
        robot.move_l(
            Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0),
            joint_max_velocity=0.12,
            joint_acceleration=0.3,
            joint_deceleration=0.07,
        )
        assert paused
        assert maximum == 7
        assert dispatcher._last_target_receipt.done()
        assert len(dispatcher.sent) == len(samples) * 7
        assert_profile(samples, [0] * 7, 0, clock[0])
    finally:
        dispatcher._tx.close()


@pytest.mark.parametrize(
    "parameter",
    ["max_velocity", "acceleration", "max_angular_velocity", "angular_acceleration"],
)
@pytest.mark.parametrize("value", [True, None, "fast", float("nan"), float("inf")])
def test_movel_rejects_invalid_tcp_parameters_before_fk_or_ik(arm, parameter, value):
    configure(arm)
    arm._kx.forward_kinematics = lambda *a: pytest.fail("Invalid input reached FK")
    with pytest.raises(ValidationError):
        arm.move_l(Pose.from_list([0] * 6), **{parameter: value})
    assert not frames(arm)


def test_movel_validates_start_before_fk(arm):
    configure(arm)
    arm._kx.forward_kinematics = lambda *a: pytest.fail("Invalid angles reached FK")
    with pytest.raises(ValidationError):
        arm.move_l(Pose.from_list([0] * 6), current_angles=[float("nan")] * 7)
    assert not frames(arm)


@pytest.mark.parametrize("mode", [ControlMode.PP, ControlMode.CSP])
def test_external_writer_cannot_override_movel_but_stop_still_can(
    arm, monkeypatch, mode
):
    configure(arm)
    arm.set_control_mode(mode)
    entered, release = threading.Event(), threading.Event()
    wait = arm._motion_timer._wait_cancelled

    def paused(seconds):
        if seconds and not entered.is_set():
            entered.set()
            assert release.wait(2)
        return wait(seconds)

    monkeypatch.setattr(arm._motion_timer, "_wait_cancelled", paused)
    with ThreadPoolExecutor() as pool:
        future = pool.submit(arm.move_l, Pose.from_list([0] * 6))
        try:
            assert entered.wait(1)
            with pytest.raises(StateError, match="external targets"):
                arm._set_angles([0.1] * 7)
            arm.emergency_stop()
            stopped = frames(arm)
        finally:
            release.set()
        future.result(2)
    assert frames(arm) == stopped
