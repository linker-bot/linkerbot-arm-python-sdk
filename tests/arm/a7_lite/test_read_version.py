"""Unit tests for A7lite Lingzu ``0x1003 AppCodeVersion`` parsing (no hardware)."""

from __future__ import annotations

import struct

import can
import pytest

from linkerbot_arm.arm.a7_lite.motor import (
    A7liteMotor,
    CommType,
    _APP_CODE_VERSION_INDEX,
    _MASTER_ID,
)
from linkerbot_arm.exceptions import StateError
from tests.test_transport_frames import FakeDispatcher

pytestmark = pytest.mark.a7_lite


def _type17_reply(motor_id: int, index: int, payload4: bytes) -> can.Message:
    assert len(payload4) == 4
    arb_id = (
        ((CommType.Type17 & 0x1F) << 24)
        | (0x00 << 16)
        | ((motor_id & 0xFF) << 8)
        | (_MASTER_ID & 0xFF)
    )
    return can.Message(
        arbitration_id=arb_id,
        is_extended_id=True,
        data=struct.pack("<HH", index, 0) + payload4,
    )


def test_read_version_parses_app_code_as_dotted_quad():
    dispatcher = FakeDispatcher()

    def on_send(message):
        dispatcher.sent.append(message)
        data = bytes(message.data)
        if (
            message.is_extended_id
            and ((message.arbitration_id >> 24) & 0x1F) == CommType.Type17
            and struct.unpack_from("<H", data)[0] == _APP_CODE_VERSION_INDEX
        ):
            dispatcher.feedback(
                _type17_reply(61, _APP_CODE_VERSION_INDEX, bytes([0, 0, 0, 1]))
            )

    dispatcher.send = on_send  # type: ignore[method-assign]
    motor = A7liteMotor(61, dispatcher)
    assert motor.read_version() == {
        "firmware_version": "0.0.0.1",
        "hardware_version": None,
    }
    # Request used Type17 + index 0x1003.
    assert ((dispatcher.sent[0].arbitration_id >> 24) & 0x1F) == CommType.Type17
    assert struct.unpack_from("<H", bytes(dispatcher.sent[0].data))[0] == 0x1003


def test_read_version_rejects_short_payload(monkeypatch):
    dispatcher = FakeDispatcher()
    motor = A7liteMotor(61, dispatcher)
    monkeypatch.setattr(motor, "_read_register", lambda *_a, **_k: bytes([1, 2]))
    with pytest.raises(StateError, match="too short"):
        motor.read_version()
