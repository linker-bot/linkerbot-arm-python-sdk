"""Exercise Lite CSP planning through the real seven-axis register encoders."""

import struct
import threading
import time
from dataclasses import replace
from types import SimpleNamespace

import can
import pytest

from linkerbot_arm import (
    A7lite,
    ControlMode,
    JointEnableState,
    JointFeedback,
    Pose,
    StateError,
    ValidationError,
)
from tests.test_motion_batches import make_arm
from tests.test_stop_resume import Dispatcher
from tests.test_transport_frames import FakeDispatcher

ORIGIN = Pose(x=0, y=0, z=0, rx=0, ry=0, rz=0)
GOAL = Pose(x=0.0001, y=0, z=0, rx=0, ry=0, rz=0)


@pytest.fixture
def arm():
    bus = FakeDispatcher()
    arm = make_arm(A7lite, bus)
    arm._closed = False
    arm._control_modes = [ControlMode.CSP] * 7
    arm._kx.forward_kinematics = lambda _: ORIGIN
    stamp = time.monotonic()
    for motor in arm._motors:
        motor._enabled = True
        motor._limit_spd = 0.25
        motor._feedback = JointFeedback(0.0, 0.0, 0.0, stamp, stamp, stamp)
    yield arm
    arm._motion_timer.cancel()
    arm._motion_timer._wait_worker_done()


def points(arm):
    values = [struct.unpack("<HHf", m.data) for m in arm._can_dispatcher.sent]
    assert all(reg == 0x7016 and reserved == 0 for reg, reserved, _ in values)
    assert len(values) % 7 == 0
    return [
        [angle for _, _, angle in values[i : i + 7]] for i in range(0, len(values), 7)
    ]


def test_joint_motion_synchronizes_axes_and_does_not_write_pp_registers(arm):
    target = [0.012, -0.006, 0.003, 0.0, 0.001, -0.012, 0.004]
    arm.move_j(target, blocking=False)
    arm.wait_motion_done()
    samples = points(arm)
    assert len(samples) > 2
    scales = [sample[0] / target[0] for sample in samples]
    assert 0 < scales[0] < 1 and scales == sorted(scales)
    for scale, sample in zip(scales, samples):
        assert sample == pytest.approx([q * scale for q in target], abs=2e-9)
    assert samples[-1] == pytest.approx(target)


def test_point_uses_ik_once_and_streams_the_solution(arm):
    solved = [0.004] * 7
    calls = []

    def inverse(pose, *, current_angles):
        calls.append((pose, current_angles))
        return solved

    arm.inverse_kinematics = inverse
    arm.move_p(GOAL)
    assert calls == [(GOAL, [0.0] * 7)]
    assert len(points(arm)) > 1 and points(arm)[-1] == pytest.approx(solved)


def test_line_validates_all_waypoints_before_one_is_sent(arm):
    arm._kx.plan_move_l = lambda *a, **kw: [
        SimpleNamespace(angles=[0.00001] * 7),
        SimpleNamespace(angles=[99.0] * 7),
    ]
    with pytest.raises(ValidationError, match="out of range"):
        arm.move_l(GOAL)
    assert not arm._can_dispatcher.sent
    arm._kx.plan_move_l = lambda *a, **kw: [
        SimpleNamespace(angles=[0.00001] * 7),
        SimpleNamespace(angles=[0.00002] * 7),
    ]
    arm.move_l(GOAL)
    assert len(points(arm)) == 2
    assert points(arm)[-1] == pytest.approx([0.00002] * 7)


def test_stop_while_ik_is_active_blocks_external_targets_and_late_results(
    arm, monkeypatch
):
    entered, release = threading.Event(), threading.Event()

    def inverse(*a, **kw):
        entered.set()
        assert release.wait(2)
        return [0.02] * 7

    arm.inverse_kinematics = inverse
    arm.move_p(GOAL, blocking=False)
    try:
        assert entered.wait(1)
        with pytest.raises(StateError, match="external"):
            arm.set_csp_angles([0.01] * 7)
        for motor in arm._motors:
            monkeypatch.setattr(motor, "_query_drive_state", lambda: (True, 0))
            monkeypatch.setattr(motor, "_read_run_mode", lambda: 5)
        with pytest.raises(StateError, match="before changing control modes"):
            arm.set_control_mode(ControlMode.PP)
        with pytest.raises(StateError, match="during an SDK motion"):
            arm.set_joint_limits([(-1, 1)] * 7)
        with pytest.raises(StateError, match="during an SDK motion"):
            arm.calibrate_zero()
        arm.emergency_stop()
        count = len(arm._can_dispatcher.sent)
    finally:
        release.set()
    arm.wait_motion_done()
    assert len(arm._can_dispatcher.sent) == count
    assert arm.get_control_angles() == [0.0] * 7


def test_background_planning_failure_is_reported_to_waiter(arm):
    arm._motors[-1]._feedback = JointFeedback()
    arm.move_j([0.01] * 7, blocking=False)
    with pytest.raises(StateError, match="fresh"):
        arm.wait_motion_done()
    assert not arm._can_dispatcher.sent


@pytest.mark.parametrize("method", ["move_p", "move_l"])
@pytest.mark.parametrize("change", ["stale", "moved", "fault"])
def test_new_feedback_is_checked_before_first_csp_target(arm, method, change):
    motor = arm._motors[-1]

    def change_feedback():
        if change == "stale":
            motor._feedback = JointFeedback()
        elif change == "moved":
            motor._feedback = replace(motor._feedback, angle=0.05)
        else:
            motor._fault_code = 1

    def inverse(*args, **kwargs):
        change_feedback()
        return [0.005] * 7

    def line(*args, **kwargs):
        change_feedback()
        return [SimpleNamespace(angles=[0.00001] * 7)]

    arm.inverse_kinematics = inverse
    arm._kx.plan_move_l = line
    with pytest.raises(
        StateError,
        match={
            "stale": "fresh complete",
            "moved": "does not match measured",
            "fault": "has a fault",
        }[change],
    ):
        getattr(arm, method)(GOAL)
    assert not arm._can_dispatcher.sent


def test_enable_replaces_cancelled_target_before_next_csp_move(arm, monkeypatch):
    bus = Dispatcher()
    arm._can_dispatcher = bus
    for motor in arm._motors:
        motor._dispatcher = bus
        monkeypatch.setattr(
            motor, "disable", lambda motor=motor: setattr(motor, "_enabled", False)
        )
        monkeypatch.setattr(motor, "_read_run_mode", lambda: 5)
        monkeypatch.setattr(
            motor, "enable", lambda motor=motor: setattr(motor, "_enabled", True)
        )
        monkeypatch.setattr(
            motor, "_query_drive_state", lambda motor=motor: (motor._enabled, 0)
        )
        monkeypatch.setattr(
            motor,
            "_query_enable_after_command",
            lambda timeout_s, motor=motor: JointEnableState(
                motor._id, motor._enabled, time.monotonic(), 0
            ),
        )

    try:
        bus.send(can.Message(arbitration_id=51, data=b"block"))
        assert bus.entered.wait(1)
        arm.set_csp_angles([0.4] * 7)
        cancelled = bus._last_target_receipt
        arm.disable()
        assert cancelled.done() and cancelled.exception()
        bus.release.set()

        arm.enable()
        assert arm.get_control_angles() == [0.0] * 7
        arm.move_j([0.002] * 7)
        payloads = [bytes(message.data) for message in bus.sent[1:]]
        assert payloads[:7] == [struct.pack("<HHf", 0x7016, 0, 0.0)] * 7
        assert struct.pack("<HHf", 0x7016, 0, 0.4) not in payloads
        assert payloads[-7:] == [struct.pack("<HHf", 0x7016, 0, 0.002)] * 7
    finally:
        bus.release.set()
        bus._tx.close()
