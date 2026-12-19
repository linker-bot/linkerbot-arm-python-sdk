"""Unit tests for H75 Weiyi ``0x02`` serial-number parsing (no hardware)."""

from __future__ import annotations

import can
import pytest

from linkerbot_arm.arm.h75.motor import H75Motor, InternalSensorType
from linkerbot_arm.exceptions import StateError
from tests.test_transport_frames import FakeDispatcher

pytestmark = pytest.mark.h75


def test_read_serial_number_parses_six_bytes():
    dispatcher = FakeDispatcher()

    def on_send(message):
        dispatcher.sent.append(message)
        if bytes(message.data) == bytes([InternalSensorType.SERIAL_NUMBER]):
            dispatcher.feedback(
                can.Message(
                    arbitration_id=message.arbitration_id,
                    is_extended_id=False,
                    data=bytes([0x02, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6]),
                )
            )

    dispatcher.send = on_send  # type: ignore[method-assign]
    motor = H75Motor(61, dispatcher)
    assert motor.read_serial_number() == "A1B2C3D4E5F6"


def test_read_serial_number_rejects_short_payload():
    dispatcher = FakeDispatcher()

    def on_send(message):
        dispatcher.feedback(
            can.Message(
                arbitration_id=message.arbitration_id,
                is_extended_id=False,
                data=bytes([0x02, 0x01, 0x02, 0x03, 0x04]),
            )
        )

    dispatcher.send = on_send  # type: ignore[method-assign]
    motor = H75Motor(61, dispatcher)
    with pytest.raises(StateError, match="too short"):
        motor.read_serial_number()
