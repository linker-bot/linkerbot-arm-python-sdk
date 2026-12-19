"""H75 measured hold and selective motion cancellation without physical CAN."""

import threading
import time

import can
import pytest

from linkerbot_arm import ControlMode, JointEnableState, StateError
from linkerbot_arm._transport.reception import reception_time
from linkerbot_arm.arm.h75.motor import SensorType
from tests.arm.h75.test_h75 import arm as arm
from tests.arm.h75.test_h75 import configure, frames
from tests.test_stop_resume import Dispatcher


def test_latched_stop_cancels_pending_positions_but_keeps_query_traffic(
    arm, monkeypatch
):
    configure(arm)
    bus = Dispatcher()
    arm._can_dispatcher = bus
    for motor in arm._motors:
        motor._dispatcher = bus
        motor._enabled = True
        monkeypatch.setattr(motor, "_query_enabled", lambda: True)

    errors = []

    def capture_stop():
        try:
            arm.emergency_stop()
        except BaseException as error:
            errors.append(error)

    stop = threading.Thread(target=capture_stop)
    try:
        bus.send(can.Message(arbitration_id=61, data=b"block"))
        assert bus.entered.wait(1)
        arm.set_angles([0.2] * 7)
        pending = bus._last_target_receipt
        bus.send(can.Message(arbitration_id=61, data=b"\x94"))

        stop.start()
        deadline = time.monotonic() + 1
        while not pending.done() and time.monotonic() < deadline:
            time.sleep(0.001)
        assert pending.done() and pending.exception()
        bus.release.set()
        stop.join(2)
        assert not stop.is_alive() and not errors
        assert [bytes(m.data) for m in bus.sent] == (
            [b"block", b"\x94"] + [b"\x0a" + bytes(4)] * 7
        )
        with pytest.raises(StateError, match="resume"):
            arm.set_angles([0.5] * 7)
        with pytest.raises(StateError, match="resume"):
            arm.move_j([0.5] * 7)
        before_resume = list(bus.sent)
        arm.resume()
        assert bus.sent == before_resume
        arm.set_angles([0.5] * 7)
        bus._last_target_receipt.result(timeout=1)
        assert len(bus.sent) == 16
    finally:
        bus.release.set()
        if stop.ident is not None:
            stop.join(2)
        bus._tx.close()


def test_stop_requires_fresh_position_and_resume_requires_fresh_current(arm):
    configure(arm)
    bus = arm._can_dispatcher
    for motor in arm._motors:
        bus.enabled_by_id[motor._id] = 1
        motor._enabled = True
    with reception_time(time.monotonic() - 2):
        arm._motors[-1]._consume_poll(SensorType.POSITION, bytes(4))
        arm._motors[-1]._consume_poll(SensorType.CURRENT, bytes(4))
    with pytest.raises(StateError, match=r"hold unconfirmed.*J7.*position feedback"):
        arm.emergency_stop()
    holds = [(mid, b"\x0a" + bytes(4)) for mid in range(61, 67)]
    assert frames(arm) == holds
    assert arm._motion_timer._halted
    arm._motors[-1]._consume_poll(SensorType.POSITION, bytes(4))
    with pytest.raises(StateError, match="fresh complete"):
        arm.resume()
    assert frames(arm) == holds
    assert arm._motion_timer._halted

    # A deployed combined reply refreshes position/velocity/current together.
    arm._motors[-1]._update_combined_feedback(b"\x94" + bytes(7))
    arm.emergency_stop()
    arm.resume()
    assert not arm._motion_timer._halted
    assert arm.get_state().joint_torques is None


def test_resume_does_not_issue_enable_queries_or_position_writes(arm, monkeypatch):
    configure(arm)
    for motor in arm._motors:
        motor._enabled = True
    arm.emergency_stop()
    arm._can_dispatcher.sent.clear()

    def unexpected(*args, **kwargs):
        pytest.fail("resume attempted CAN I/O")

    monkeypatch.setattr(arm._can_dispatcher, "send", unexpected)
    for motor in arm._motors:
        monkeypatch.setattr(motor, "_query_enabled", unexpected)
    arm.resume()
    assert not arm._motion_timer._halted
    assert arm._control_mode is ControlMode.PP


def test_enable_reseeds_cancelled_pending_position(arm, monkeypatch):
    configure(arm)
    bus = Dispatcher()
    arm._can_dispatcher = bus
    for motor in arm._motors:
        motor._dispatcher = bus
        motor._enabled = True

        def disabled(motor=motor):
            motor._enabled = False

        def enabled(motor=motor):
            assert motor.control_angle.angle == 0.0
            motor._enabled = True

        monkeypatch.setattr(motor, "disable", disabled)
        monkeypatch.setattr(motor, "_request_enable", enabled)
        monkeypatch.setattr(
            motor,
            "_query_enable_state",
            lambda timeout_s, motor=motor: JointEnableState(
                motor._id, motor._enabled, time.monotonic()
            ),
        )
        monkeypatch.setattr(motor, "_read_enabled", lambda motor=motor: motor._enabled)
        monkeypatch.setattr(motor, "lock_brake", lambda: None)
        monkeypatch.setattr(motor, "release_brake", lambda: None)
        monkeypatch.setattr(motor, "set_control_mode", lambda mode: None)
        monkeypatch.setattr(motor, "_read_control_mode", lambda: ControlMode.PP)
        monkeypatch.setattr(motor, "reset_error", lambda: None)
    monkeypatch.setattr(arm, "reset_error", lambda: None)

    try:
        bus.send(can.Message(arbitration_id=61, data=b"block"))
        assert bus.entered.wait(1)
        arm.set_angles([0.4] * 7)
        cancelled = bus._last_target_receipt
        arm.disable()
        assert cancelled.done() and cancelled.exception()
        bus.release.set()

        arm.enable()
        assert all(motor.enabled for motor in arm._motors)
        assert [bytes(m.data) for m in bus.sent] == [b"block"] + [
            b"\x0a" + bytes(4)
        ] * 7
        assert not arm._motion_timer._halted
    finally:
        bus.release.set()
        bus._tx.close()
