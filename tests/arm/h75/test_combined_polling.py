"""Exercise default H75 polling choices through the production decoder."""

import struct
import time

import can
import pytest

from linkerbot_arm.arm.h75.consts import (
    DEFAULT_COMBINED_INTERVAL_S,
    DEFAULT_POLL_INTERVALS,
)
from linkerbot_arm.arm.h75.motor import H75Motor
from linkerbot_arm.exceptions import StateError


class ReplyBus:
    def __init__(self, response):
        self.response = response
        self.sent = []
        self.callback = None

    def subscribe(self, callback):
        self.callback = callback

    def send(self, message):
        opcode = message.data[0]
        self.sent.append(opcode)
        data = self.response if opcode == 0x94 else bytes(4)
        if data is not None:
            self.callback(
                can.Message(
                    arbitration_id=message.arbitration_id,
                    is_extended_id=False,
                    data=bytes([opcode]) + data,
                )
            )


def wait_until(predicate):
    deadline = time.monotonic() + 1
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(0.001)


CVP = (-65536).to_bytes(3, "big", signed=True) + struct.pack(">hh", -8192, 4096)


def test_combined_reply_updates_all_fields_and_preserves_units():
    bus = ReplyBus(CVP)
    motor = H75Motor(61, bus, current_full_scale_a=45)
    try:
        motor.start_polling(
            DEFAULT_POLL_INTERVALS, combined_interval_s=DEFAULT_COMBINED_INTERVAL_S
        )
        wait_until(lambda: hasattr(motor, "_current"))
        angle, velocity, current = motor.angle, motor.velocity, motor.current
        assert angle.angle == pytest.approx(-0.062831853)
        assert velocity.velocity == pytest.approx(-3.14159265)
        assert current.current == pytest.approx(11.25)
        assert angle.timestamp == velocity.timestamp == current.timestamp
        assert {6, 5, 4}.isdisjoint(bus.sent)
    finally:
        motor.stop_polling()


@pytest.mark.parametrize("invalid", [None, b"\x01"])
def test_unsupported_or_truncated_combined_reply_raises(invalid):
    bus = ReplyBus(invalid)
    motor = H75Motor(61, bus)
    try:
        with pytest.raises(StateError, match="61.*0x94"):
            motor.start_polling(
                DEFAULT_POLL_INTERVALS, combined_interval_s=DEFAULT_COMBINED_INTERVAL_S
            )
        assert bus.sent == [0x94]
    finally:
        motor.stop_polling()


def test_combined_silence_reports_loss_without_switching(caplog):
    bus = ReplyBus(CVP)
    motor = H75Motor(61, bus)
    try:
        motor.start_polling(
            DEFAULT_POLL_INTERVALS, combined_interval_s=DEFAULT_COMBINED_INTERVAL_S
        )
        wait_until(lambda: hasattr(motor, "_current"))
        bus.response = None
        wait_until(lambda: "lost 0x94 feedback" in caplog.text)
        assert motor._combined_active
        assert {6, 5, 4}.isdisjoint(bus.sent)
        bus.response = CVP
        previous = motor._combined_received_at
        wait_until(lambda: motor._combined_received_at > previous)
    finally:
        motor.stop_polling()


def test_explicit_intervals_keep_high_resolution_reads():
    bus = ReplyBus(CVP)
    motor = H75Motor(61, bus)
    try:
        motor.start_polling(DEFAULT_POLL_INTERVALS)
        wait_until(lambda: {6, 5, 4}.issubset(bus.sent))
        assert 0x94 not in bus.sent
    finally:
        motor.stop_polling()
