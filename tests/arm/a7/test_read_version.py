"""Unit tests for A7 and P7 J1–J5 ``0x01 R_VERSION`` parsing (no hardware)."""

from __future__ import annotations

import can
import pytest

from linkerbot_arm.arm.a7.motor import A7Motor, InternalSensorType
from linkerbot_arm.exceptions import StateError, TimeoutError
from tests.test_transport_frames import FakeDispatcher


def test_read_version_parses_software_and_hardware():
    dispatcher = FakeDispatcher()

    def on_send(message):
        dispatcher.sent.append(message)
        if bytes(message.data) == bytes([InternalSensorType.R_VERSION]):
            dispatcher.feedback(
                can.Message(
                    arbitration_id=message.arbitration_id,
                    is_extended_id=False,
                    data=bytes([0x01, 1, 33, 86, 1]),
                )
            )

    dispatcher.send = on_send  # type: ignore[method-assign]
    motor = A7Motor(61, dispatcher)
    assert motor.read_version() == {
        "firmware_version": "1.33",
        "hardware_version": "86.1",
    }


def test_read_version_rejects_short_payload():
    dispatcher = FakeDispatcher()

    def on_send(message):
        dispatcher.feedback(
            can.Message(
                arbitration_id=message.arbitration_id,
                is_extended_id=False,
                data=bytes([0x01, 1]),
            )
        )

    dispatcher.send = on_send  # type: ignore[method-assign]
    motor = A7Motor(61, dispatcher)
    with pytest.raises(StateError, match="too short"):
        motor.read_version()


def test_check_alive_still_uses_version_command():
    dispatcher = FakeDispatcher()
    seen: list[bytes] = []

    def on_send(message):
        seen.append(bytes(message.data))
        dispatcher.feedback(
            can.Message(
                arbitration_id=message.arbitration_id,
                is_extended_id=False,
                data=bytes([0x01, 1, 0, 0, 0]),
            )
        )

    dispatcher.send = on_send  # type: ignore[method-assign]
    motor = A7Motor(61, dispatcher)
    assert motor.check_alive(timeout_s=0.5) is True
    assert seen == [bytes([0x01])]


def test_check_alive_timeout():
    dispatcher = FakeDispatcher()
    motor = A7Motor(61, dispatcher)
    with pytest.raises(TimeoutError):
        motor._read_register(InternalSensorType.R_VERSION, timeout_s=0)
    assert motor.check_alive(timeout_s=0) is False
