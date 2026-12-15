"""Decode synthetic receive frames without opening CAN."""

import math
import struct
import threading
from unittest.mock import Mock

import can
import pytest

from linkerbot_arm import A7, H75, P7, A7lite
from linkerbot_arm._transport.reception import reception_time
from linkerbot_arm.arm.a7.motor import A7Motor
from linkerbot_arm.arm.a7.motor import SensorType as V1Sensor
from linkerbot_arm.arm.a7_lite.motor import A7liteMotor
from linkerbot_arm.arm.h75.motor import H75Motor
from linkerbot_arm.arm.p7.motor_v2 import MotorV2


def make_arm(model):
    arm = model.__new__(model)
    arm._closed = False
    arm._closing = False
    bus = Mock()
    motor_classes = {
        A7: (A7Motor,) * 7,
        P7: (A7Motor,) * 5 + (MotorV2,) * 2,
        A7lite: (A7liteMotor,) * 7,
        H75: (H75Motor,) * 7,
    }[model]
    arm._motors = [cls(61 + i, bus) for i, cls in enumerate(motor_classes)]
    return arm, bus


def receive(motor, at, *, control=False):
    mid = motor._id
    extended = False
    if isinstance(motor, A7Motor):
        motor._packed_ranges = ((0, 0.001),) * 3
        data = bytes((0x0A if control else 0x08, 0, 1, 0, 0, 0, 0, 0))
    elif isinstance(motor, H75Motor):
        motor._combined_active = True
        data = bytes.fromhex("9400000100000001")
    elif isinstance(motor, A7liteMotor):
        mid = (2 << 24) | (mid << 8) | 0xFD
        extended = True
        data = bytes(8)
    else:
        data = bytes(8)
    with reception_time(at):
        motor._on_message(
            can.Message(arbitration_id=mid, is_extended_id=extended, data=data)
        )


@pytest.mark.parametrize("model", [A7, P7, A7lite, H75])
def test_snapshot_is_one_complete_revision_with_no_new_requests(model):
    arm, bus = make_arm(model)
    initial = arm.get_snapshot()
    assert initial.angles is None and initial.captured_at is None
    for i, motor in enumerate(arm._motors[:6]):
        receive(motor, 1 + i / 10, control=True)
    assert arm.wait_for_snapshot(initial, 0) is initial
    receive(arm._motors[-1], 1.6)
    first = arm.wait_for_snapshot(initial, 0)
    assert first.snapshot_sequence == 1
    assert first.captured_at == 1
    assert len(first.angles) == len(first.measured_speeds) == 7
    if model is H75:
        assert first.torques is None and len(first.currents) == 7
        assert first.currents[0] > 0
        feedback = arm._read_feedback()
        assert feedback.oldest_received_at == first.captured_at
        assert feedback.is_fresh(1.0, now=1.6)
        assert feedback.joints[0].current == first.currents[0]
    else:
        assert first.currents is None and len(first.torques) == 7
    assert first.is_fresh(0.5, now=1.2)
    assert not first.is_fresh(0.5, now=1.6)

    # Same numeric values are still new measurements when all receive times advance.
    for i, motor in enumerate(arm._motors[:-1]):
        receive(motor, 2 + i / 10)
    assert arm.get_snapshot() is first
    receive(arm._motors[-1], 1.6)
    assert arm.wait_for_snapshot(first, 0) is first
    receive(arm._motors[-1], 2.6)
    second = arm.get_snapshot()
    assert second.angles == first.angles
    assert second.snapshot_sequence == 2
    assert second.captured_at == 2
    assert arm.wait_for_snapshot(second, 0) is second
    bus.send.assert_not_called()


def test_all_three_fields_must_advance_and_be_valid():
    arm, _ = make_arm(A7)
    arm.get_snapshot()
    for motor in arm._motors:
        receive(motor, 1)
    first = arm.get_snapshot()

    for motor in arm._motors[1:]:
        receive(motor, 2)
    motor = arm._motors[0]

    def register(sensor, value, at):
        with reception_time(at):
            motor._on_message(
                can.Message(
                    arbitration_id=motor._id,
                    is_extended_id=False,
                    data=bytes([sensor]) + struct.pack("<f", value),
                )
            )

    register(V1Sensor.POSITION, 0.2, 2)
    register(V1Sensor.VELOCITY, 0.4, 2.1)
    assert arm.get_snapshot() is first
    register(V1Sensor.TORQUE, math.nan, 2.2)
    assert arm.get_snapshot() is first
    register(V1Sensor.TORQUE, 0.6, 2.3)
    assert arm.get_snapshot().snapshot_sequence == 2


def test_waiter_wakes_on_update_and_disconnect():
    arm, _ = make_arm(A7)
    previous = arm.get_snapshot()
    for disconnect in (False, True):
        received = []
        waiter = threading.Thread(
            target=lambda: received.append(arm.wait_for_snapshot(previous, 5)),
            daemon=True,
        )
        waiter.start()
        if disconnect:
            arm._closed = True
            arm._disconnect_snapshots()
        else:
            for motor in arm._motors:
                receive(motor, 1)
        waiter.join(1)
        assert not waiter.is_alive()
        assert received[0].connected is not disconnect
        assert received[0].snapshot_sequence == previous.snapshot_sequence + 1
        previous = received[0]
