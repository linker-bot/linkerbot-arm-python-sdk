"""Unit tests for MotorV2 Motorevo Firmware Version Flash read (no hardware)."""

from __future__ import annotations

import can
import pytest

from linkerbot_arm.arm.p7.motor_v2 import MotorV2
from linkerbot_arm.exceptions import StateError
from tests.test_transport_frames import FakeDispatcher

_FLASH_BASE = 0x600
_FW_INDEX = 0x0A


def test_read_version_parses_firmware_hex():
    dispatcher = FakeDispatcher()
    motor_id = 66

    def on_send(message):
        dispatcher.sent.append(message)
        assert message.arbitration_id == _FLASH_BASE + motor_id
        assert bytes(message.data) == bytes(
            [0x67, _FW_INDEX, 0x00, 0x00, 0x00, 0x00, 0x04, 0x76]
        )
        # 0xEF260325 little-endian
        payload = (0xEF260325).to_bytes(4, "little", signed=False)
        dispatcher.feedback(
            can.Message(
                arbitration_id=_FLASH_BASE + motor_id,
                is_extended_id=False,
                data=bytes([motor_id & 0xFF, _FW_INDEX]) + payload + b"\x00\xff",
            )
        )

    dispatcher.send = on_send  # type: ignore[method-assign]
    motor = MotorV2(motor_id, dispatcher)
    assert motor.read_version() == {
        "firmware_version": "0xEF260325",
        "hardware_version": None,
    }


def test_read_version_rejects_short_payload(monkeypatch):
    motor = MotorV2(56, FakeDispatcher())
    # The frame decoder only forwards complete replies; exercise the guard
    # separately from CAN framing.
    monkeypatch.setattr(motor, "_read_flash_param", lambda *_a, **_k: b"\x25")
    with pytest.raises(StateError, match="too short"):
        motor.read_version()
