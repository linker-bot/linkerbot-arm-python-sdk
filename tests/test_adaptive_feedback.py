"""Command feedback uses measured drive ranges; queries only fill missing data."""

import struct
import threading
import time
from unittest.mock import Mock

import can
import pytest
from linkerbot_transport import SendReceipt

from linkerbot_arm.arm.a7.motor import A7Motor, SensorType
from linkerbot_arm.arm.common import ControlMode
from linkerbot_arm.arm.p7.motor_v2 import MotorV2
from linkerbot_arm.exceptions import StateError, TimeoutError
from linkerbot_arm.periodic import scheduler_for


def packed(mid=61):
    # Real disabled P7 capture: cmd, p16, v12, t12, fault16.
    return can.Message(
        arbitration_id=mid,
        is_extended_id=False,
        data=bytes.fromhex("0a801f7f07ff0000"),
    )


def ranges(motor, torque=80):
    values = {0xA8: 10, 0xA9: -10, 0xAA: 10, 0xAB: -10, 0xAC: torque, 0xAD: -torque}
    motor._read_register_float = Mock(side_effect=lambda cmd, timeout: values[cmd])
    motor._read_packed_ranges(0.02)


def test_real_packed_frame_uses_per_joint_ranges_and_reception_clock(monkeypatch):
    monkeypatch.setattr(time, "monotonic", lambda: 123.0)
    motor = A7Motor(61, Mock())
    motor._on_message(packed())
    assert motor._feedback.angle_received_at is None  # no guessed scale
    ranges(motor)
    motor._on_message(packed())
    sample = motor._feedback
    assert sample.angle == pytest.approx(32799 / 65535 * 20 - 10)
    assert sample.velocity == pytest.approx(2032 / 4095 * 20 - 10)
    assert sample.torque == pytest.approx(2047 / 4095 * 160 - 80)
    assert (
        sample.angle_received_at
        == sample.velocity_received_at
        == sample.torque_received_at
        == 123
    )
    assert motor.angle.angle == sample.angle
    motor._consume_poll(SensorType.POSITION, struct.pack("<f", 9.0))
    assert motor.angle.angle == sample.angle
    smaller = A7Motor(61, Mock())
    ranges(smaller, torque=36)
    smaller._on_message(packed())
    assert smaller._feedback.torque == pytest.approx(sample.torque * 36 / 80)


def test_unsupported_or_invalid_ranges_retain_float_query_fallback():
    motor = A7Motor(61, Mock())
    motor._read_register_float = Mock(side_effect=TimeoutError("old firmware"))
    motor._read_packed_ranges(0.02)
    assert motor._packed_ranges is None
    assert motor._read_register_float.call_count == 1
    motor._read_register_float = Mock(return_value=float("nan"))
    motor._read_packed_ranges(0.02)
    assert motor._packed_ranges is None


@pytest.mark.parametrize("range_reply", ["valid", "missing", "invalid"])
def test_startup_retries_missing_ranges_before_probing_combined_feedback(range_reply):
    motor = A7Motor(61, Mock())

    def read_range(cmd, timeout):
        if timeout <= 0.02 or range_reply == "missing":
            raise TimeoutError("range reply missed the deadline")
        if range_reply == "invalid":
            return float("nan")
        return -10 if cmd & 1 else 10

    def reply_to_probe(data):
        assert data == b"\x08\x00\x00\x00\x00"
        reply = packed()
        reply.data[0] = 0x08
        motor._on_message(reply)

    motor._read_register_float = Mock(side_effect=read_range)
    motor._read_register = Mock(return_value=b"\x05")
    motor._send_checked = Mock(side_effect=reply_to_probe)
    motor._read_packed_ranges(0.02)
    assert motor._packed_ranges is None
    if range_reply == "valid":
        motor._probe_current_feedback()
        motor._send_checked.assert_called_once()
        assert motor._feedback.angle == pytest.approx(32799 / 65535 * 20 - 10)
    else:
        with pytest.raises(StateError, match="packed ranges required"):
            motor._probe_current_feedback()
        motor._read_register.assert_not_called()
        motor._send_checked.assert_not_called()
    assert motor._read_register_float.call_count > 1


def test_each_measurement_skips_queries_during_command_feedback_then_resumes(
    monkeypatch,
):
    dispatcher = Mock()
    del dispatcher._submit_target_frames
    motor = A7Motor(61, dispatcher)
    ranges(motor)
    clock = [123.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    motor._on_message(packed())
    for sensor in (SensorType.POSITION, SensorType.VELOCITY, SensorType.TORQUE):
        relay = motor._get_relay(sensor)
        assert motor._begin_poll(relay, sensor, 0.01, lambda: None) is None
    dispatcher.send.assert_not_called()
    clock[0] += 0.012  # One period is sufficient; no 1.5-period rate halving.
    for sensor in (SensorType.POSITION, SensorType.VELOCITY, SensorType.TORQUE):
        pending = motor._begin_poll(
            motor._get_relay(sensor), sensor, 0.01, lambda: None
        )
        assert pending is not None
        pending.cancel()
    assert [m.args[0].data[0] for m in dispatcher.send.call_args_list] == [6, 5, 3]


def test_queued_query_holds_relay_until_physical_dispatch_and_reply_timeout():
    dispatcher = Mock()
    motor = A7Motor(61, dispatcher)
    dispatcher._arm_periodic_scheduler = None
    receipt = SendReceipt()
    dispatcher._submit_target_frames.return_value = receipt
    submitted = threading.Event()
    dispatcher._submit_target_frames.side_effect = lambda frames: (
        submitted.set(),
        receipt,
    )[1]
    try:
        motor.start_polling({SensorType.POSITION: 0.01})
        assert submitted.wait(1)
        time.sleep(0.07)  # multiple old queue-based deadlines
        assert dispatcher._submit_target_frames.call_count == 1
        assert motor._get_relay(6)._request_lock.locked()
        receipt.set_exception(RuntimeError("physical send failed"))
        deadline = time.monotonic() + 1
        while dispatcher._submit_target_frames.call_count < 2:
            assert time.monotonic() < deadline
            time.sleep(0.001)
    finally:
        motor.stop_polling()
    assert not motor._get_relay(6)._request_lock.locked()
    assert not scheduler_for(dispatcher)._tasks


def test_v2_control_replies_suppress_redundant_holds(monkeypatch):
    motor = MotorV2(66, Mock())
    clock = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    motor._feedback_interval = 0.0025
    motor._on_message(
        can.Message(
            arbitration_id=66,
            is_extended_id=False,
            data=bytes.fromhex("0080187ff7ff0013"),
        )
    )
    motor._heartbeat_once(None)
    motor._dispatcher.send.assert_not_called()


def test_a7_holds_require_explicit_pp_and_successful_enable():
    motor = A7Motor(61, Mock())
    motor._send_checked = Mock()
    motor.enable()
    assert not motor._adaptive_hold_ready
    motor.set_control_mode(ControlMode.PP)
    motor.enable()
    assert motor._adaptive_hold_ready
    motor._send_checked.side_effect = TimeoutError("enable did not complete")
    with pytest.raises(TimeoutError):
        motor.enable()
    assert not motor._adaptive_hold_ready


@pytest.mark.parametrize(
    ("mode", "enabled", "reply", "change_mode", "error"),
    [
        (5, 1, "08001f7f07ff0000", False, None),
        (4, 0, "08001f7f07ff0000", True, None),
        (4, 0, None, False, "did not enter PP"),
        (5, 0, "0801", False, "no complete 0x08"),
        (2, 1, None, False, "requires PP"),
    ],
)
def test_default_v1_polling_validates_mode_and_complete_reply(
    mode, enabled, reply, change_mode, error
):
    initial_mode = mode

    class Bus:
        def subscribe(self, callback):
            self.callback = callback

        def send(self, message):
            nonlocal mode
            sent.append(bytes(message.data))
            cmd = message.data[0]
            if cmd == 0x55:
                data = bytes((cmd, mode))
            elif cmd == 0x2B:
                data = bytes((cmd, enabled))
            elif cmd == 0x07:
                if change_mode:
                    mode = message.data[1]
                return
            elif cmd == 0x08 and reply:
                data = bytes.fromhex(reply)
            else:
                return
            self.callback(
                can.Message(
                    arbitration_id=61,
                    data=data,
                    is_extended_id=False,
                )
            )

    sent = []
    motor = A7Motor(61, Bus())
    ranges(motor)
    intervals = {SensorType.POSITION: 1 / 300}
    try:
        if error:
            with pytest.raises(StateError, match=error):
                motor._start_combined_polling(intervals)
            assert {frame[0] for frame in sent} <= {0x55, 0x08, 0x2B, 0x07}
            assert (b"\x08\x00\x00\x00\x00" in sent) == (mode == 5)
        else:
            motor._start_combined_polling(intervals)
            assert motor.torque.torque == pytest.approx(2047 / 4095 * 160 - 80)
            # A prior 0x08 reply does not suppress the next scheduled probe.
            motor.stop_polling()
            count = len(sent)
            pending = motor._begin_poll(motor._get_relay(0x08), 0x08, 1.0, lambda: None)
            assert pending is not None
            pending.cancel()
            assert sent[count:] == [b"\x08\x00\x00\x00\x00"]
            # A complete position-control reply does replace the probe.
            motor._on_message(packed())
            assert (
                motor._begin_poll(motor._get_relay(0x08), 0x08, 1.0, lambda: None)
                is None
            )
        if initial_mode != 5:
            assert sent[:2] == [b"\x55", b"\x2b"]
            assert (b"\x07\x05" in sent) == (enabled == 0)
    finally:
        motor.stop_polling()


@pytest.mark.parametrize("respond", [True, False])
def test_p7_v2_default_probes_fa_without_position_command(monkeypatch, respond):
    motor = MotorV2(66, Mock())
    sent = []

    def send(data):
        sent.append(data)
        if respond:
            motor._on_feedback_frame(bytes.fromhex("0080187ff7ff0013"))

    monkeypatch.setattr(motor, "_send_control", send)
    if respond:
        motor._probe_state_query()
    else:
        with pytest.raises(StateError, match="66.*FA"):
            motor._probe_state_query()
    assert sent == [bytes.fromhex("fffffffffffffffa")]
