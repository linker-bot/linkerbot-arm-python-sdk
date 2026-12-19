"""Control profile values are distinct from measured velocity; never open CAN."""

import struct
from queue import Full
from types import SimpleNamespace
from unittest.mock import Mock, call

import can
import pytest

from linkerbot_arm import A7, P7, A7lite, ControlMode, StateError, ValidationError
from linkerbot_arm.arm.a7.motor import A7Motor
from linkerbot_arm.arm.a7_lite.motor import A7liteMotor
from linkerbot_arm.arm.common.model import AccelerationState, VelocityState
from linkerbot_arm.arm.p7.motor_v2 import MotorV2
from linkerbot_arm.motion_timer import MotionTimer


class ProfileDispatcher:
    def __init__(self):
        self.callbacks = []
        self.sent = []

    def subscribe(self, callback):
        self.callbacks.append(callback)

    def send(self, message):
        self.sent.append(message)
        values = {0x05: 0.0, 0x06: 0.0, 0x1C: 0.5, 0x1D: 1.0}
        command = message.data[0]
        reply = can.Message(
            arbitration_id=message.arbitration_id,
            is_extended_id=False,
            data=b"\x2b\x01"
            if command == 0x2B
            else (bytes([command]) + struct.pack("<f", values.get(command, 1.0))),
        )
        for callback in self.callbacks:
            callback(reply)


def test_stationary_motor_uses_profile_register_for_duration(monkeypatch):
    dispatcher = ProfileDispatcher()
    motors = [A7Motor(mid, dispatcher) for mid in range(61, 68)]
    for motor in motors:
        motor.read_initial_state(timeout_s=0)
        assert motor.velocity.velocity == 0
        assert motor.control_velocity.velocity == 0.5
    for mid in range(61, 68):
        commands = [
            frame.data[0] for frame in dispatcher.sent if frame.arbitration_id == mid
        ]
        assert commands.count(0x05) == 1
        assert commands.count(0x1C) == 1
    arm = A7.__new__(A7)
    arm._motors = motors
    arm._control_mode = ControlMode.PP
    arm._kx = SimpleNamespace(get_joint_limits=lambda: [(-3, 3)] * 7)
    arm._motion_timer = MotionTimer()
    arm._set_angles = Mock()
    # Capture the real computed duration without creating a long-running timer.
    start = Mock()
    monkeypatch.setattr(arm._motion_timer, "start", start)
    arm.wait_motion_done = Mock()
    arm.move_j([0.5] * 7, blocking=True)
    start.assert_called_once_with(1.5)
    arm.wait_motion_done.assert_called_once()
    arm._set_angles.assert_called_once_with([0.5] * 7)


@pytest.fixture(params=[A7, A7lite, P7])
def arm(request):
    arm = request.param.__new__(request.param)
    arm._motors = [
        Mock(
            _id=mid,
            _enabled=True,
            _enable_pending=False,
            _enable_feedback=None,
            _fault_code=0,
        )
        for mid in range(61, 68)
    ]
    arm._control_mode = ControlMode.PP
    arm._control_modes = [ControlMode.PP] * 7 if request.param is A7lite else None
    arm._kx = SimpleNamespace(get_joint_limits=lambda: [(-3, 3)] * 7)
    arm._motion_timer = MotionTimer()
    arm.get_angles = Mock(return_value=[0.0] * 7)
    arm.get_control_velocities = Mock(return_value=[0.5] * 7)
    arm.get_control_acceleration = Mock(return_value=[1.0] * 7)
    arm.set_velocities = Mock()
    arm.set_accelerations = Mock()
    arm._set_angles = Mock()
    arm.inverse_kinematics = Mock(return_value=[0.5] * 7)
    yield arm
    arm._motion_timer.cancel()


@pytest.mark.parametrize("method", ["move_j", "move_p"])
@pytest.mark.parametrize("field", ["velocity", "acceleration"])
@pytest.mark.parametrize("value", [0, -1, float("nan"), float("inf"), None])
def test_invalid_profile_rejected_before_any_motion_or_limit_write(
    arm, method, field, value
):
    getter = (
        arm.get_control_velocities
        if field == "velocity"
        else arm.get_control_acceleration
    )
    values = getter.return_value.copy()
    values[2] = value
    getter.return_value = values
    with pytest.raises(StateError, match="Joint 3"):
        getattr(arm, method)([0.5] * 7, blocking=False)
    arm._set_angles.assert_not_called()
    arm.set_velocities.assert_not_called()
    arm.set_accelerations.assert_not_called()
    assert not arm.is_moving()


def test_joint_duration_rejects_incomplete_and_invalid_feedback(arm):
    with pytest.raises(StateError, match="counts"):
        arm._move_duration([0] * 7, [0.5] * 7, [0.5] * 6, [1] * 7)
    with pytest.raises(StateError, match="Joint 3"):
        arm._move_duration(
            [0, 0, float("nan"), 0, 0, 0, 0], [0.5] * 7, [0.5] * 7, [1] * 7
        )


def test_stationary_axes_do_not_require_positive_speed(arm):
    assert arm._move_duration([0] * 7, [0.5] + [0] * 6, [0.5] + [0] * 6, [1] * 7) == 1.5
    assert arm._move_duration([0] * 7, [0] * 7, [0] * 7, [0] * 7) == 0


def test_missing_cached_profile_is_reported_before_submission(arm):
    arm.get_control_velocities.side_effect = AttributeError("missing _control_velocity")
    with pytest.raises(StateError, match="unavailable"):
        arm.move_j([0.5] * 7, blocking=False)
    arm._set_angles.assert_not_called()
    arm.set_velocities.assert_not_called()
    assert not arm.is_moving()


@pytest.mark.parametrize(
    "values", [[0.5] * 6, [float("nan")] * 7, [1e100] * 7, [4.0] * 7]
)
def test_target_validation_precedes_parameter_reads(arm, values):
    arm.get_angles.side_effect = AssertionError("must validate before reading")
    with pytest.raises((ValueError, ValidationError)):
        arm.move_j(values)
    arm.get_angles.assert_not_called()
    arm._set_angles.assert_not_called()


@pytest.mark.parametrize("cls", [A7Motor, A7liteMotor])
@pytest.mark.parametrize("field", ["velocity", "acceleration"])
def test_rejected_profile_write_preserves_cached_admitted_value(cls, field):
    dispatcher = Mock()
    motor = cls(61, dispatcher)
    motor._control_velocity = VelocityState(velocity=0.5, timestamp=1)
    motor._control_acceleration = AccelerationState(acceleration=1.0, timestamp=1)
    before = getattr(motor, "_control_" + field)
    dispatcher.send.side_effect = Full("queue full")
    with pytest.raises(Full):
        getattr(motor, "set_" + field)(2.0)
    assert getattr(motor, "_control_" + field) is before
    dispatcher.send.side_effect = None
    getattr(motor, "set_" + field)(2.0)
    assert getattr(getattr(motor, "_control_" + field), field) == 2.0


@pytest.fixture(params=[A7, P7])
def deceleration_arm(request):
    arm = request.param.__new__(request.param)
    arm._motors = [Mock() for _ in range(7)]
    arm._motion_timer = MotionTimer()
    arm._closed = False
    arm._closing = False
    arm._stream_target_state = ([0.0] * 7, [0.0] * 7, 0.0)
    yield arm
    arm._motion_timer.cancel()


def test_set_decelerations_updates_only_deceleration_for_all_joints(deceleration_arm):
    arm = deceleration_arm
    values = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 50.0]
    assert arm.set_decelerations(decelerations=values) is None

    for motor, value in zip(arm._motors, values):
        assert motor.method_calls == [call.set_deceleration(value)]
    if isinstance(arm, P7):
        assert arm._stream_target_state is None


@pytest.mark.parametrize(
    "values",
    [
        [],
        [1.0] * 6,
        [1.0] * 8,
        *(
            [1.0] * 6 + [bad]
            for bad in (0.99, 50.01, float("nan"), float("inf"), -float("inf"))
        ),
    ],
)
def test_set_decelerations_rejects_invalid_group_before_any_write(
    deceleration_arm, values
):
    arm = deceleration_arm
    before = arm._stream_target_state
    expected = ValueError if len(values) != 7 else ValidationError
    with pytest.raises(expected):
        arm.set_decelerations(values)

    for motor in arm._motors:
        assert motor.method_calls == []
    assert arm._stream_target_state is before


def test_set_decelerations_propagates_failure_without_sending_later_joints(
    deceleration_arm,
):
    arm = deceleration_arm
    error = Full("queue full")
    arm._motors[2].set_deceleration.side_effect = error
    with pytest.raises(Full) as caught:
        arm.set_decelerations([10.0] * 7)
    assert caught.value is error
    for motor in arm._motors[:3]:
        motor.set_deceleration.assert_called_once_with(10.0)
    for motor in arm._motors[3:]:
        assert motor.method_calls == []


@pytest.mark.parametrize("state", ["moving", "closed", "closing"])
def test_p7_set_decelerations_respects_configuration_guard(state):
    arm = P7.__new__(P7)
    arm._motors = [Mock() for _ in range(7)]
    arm._motion_timer = MotionTimer()
    if state == "moving":
        arm._motion_timer._event.clear()
    else:
        setattr(arm, "_" + state, True)
    try:
        with pytest.raises(StateError):
            arm.set_decelerations([10.0] * 7)
        for motor in arm._motors:
            assert motor.method_calls == []
    finally:
        arm._motion_timer.cancel()


def test_a7_motor_deceleration_uses_legacy_0x21_float_command():
    dispatcher = ProfileDispatcher()
    motor = A7Motor(61, dispatcher)
    motor.set_deceleration(12.5)

    assert dispatcher.sent[-1].data == bytes([0x21]) + struct.pack("<f", 12.5)


def test_p7_set_decelerations_preserves_v2_noop_and_acceleration_caches():
    arm = P7.__new__(P7)
    arm._motion_timer = MotionTimer()
    dispatcher = ProfileDispatcher()
    arm._motors = [A7Motor(mid, dispatcher) for mid in range(61, 66)] + [
        MotorV2(mid, dispatcher) for mid in (66, 67)
    ]
    profiles = [AccelerationState(acceleration=10.0, timestamp=1) for _ in range(7)]
    for motor, profile in zip(arm._motors, profiles):
        motor._control_acceleration = profile

    arm.set_decelerations([12.5] * 7)

    assert [message.arbitration_id for message in dispatcher.sent] == list(
        range(61, 66)
    )
    assert all(
        message.data == bytes([0x21]) + struct.pack("<f", 12.5)
        for message in dispatcher.sent
    )
    assert all(
        motor._control_acceleration is profile
        for motor, profile in zip(arm._motors, profiles)
    )
