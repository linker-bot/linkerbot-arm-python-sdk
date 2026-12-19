"""Exercise mode transitions and validate complete commands before sending."""

import struct
from types import SimpleNamespace
from unittest.mock import Mock

import can
import pytest

from linkerbot_arm import A7lite, ControlMode, StateError, TimeoutError, ValidationError
from linkerbot_arm.arm.a7_lite.motor import A7liteMotor
from linkerbot_arm.motion_timer import MotionTimer


@pytest.fixture
def device():
    dispatcher = Mock()
    arm = A7lite.__new__(A7lite)
    arm._motors = [A7liteMotor(i, dispatcher) for i in range(61, 68)]
    dispatcher.modes = dict.fromkeys(range(61, 68), 1)
    dispatcher.states = dict.fromkeys(range(61, 68), 0)
    dispatcher.faults = dict.fromkeys(range(61, 68), 0)
    dispatcher.missing = set()
    dispatcher.drop_running = set()
    dispatcher.refuse_stop = set()

    def send(message):
        comm, mid = message.arbitration_id >> 24, message.arbitration_id & 0xFF
        motor = arm._motors[mid - 61]
        if comm == 24:
            state, fault = dispatcher.states[mid], dispatcher.faults[mid]
            if mid in dispatcher.missing or (
                state == 2 and mid in dispatcher.drop_running
            ):
                return
            motor._on_message(
                can.Message(
                    arbitration_id=(2 << 24)
                    | (state << 22)
                    | (fault << 16)
                    | (mid << 8)
                    | 0xFD,
                    data=bytes.fromhex("80008000800000FA"),
                )
            )
        elif comm == 17:
            register = struct.unpack_from("<H", message.data)[0]
            assert register == 0x7005
            motor._on_message(
                can.Message(
                    arbitration_id=(17 << 24) | (mid << 8) | 0xFD,
                    data=struct.pack("<HHI", register, 0, dispatcher.modes[mid]),
                )
            )
        elif comm == 18 and message.data[:2] == b"\x05\x70":
            dispatcher.modes[mid] = message.data[4]
        elif comm == 3:
            dispatcher.states[mid] = 2
        elif comm == 4:
            if mid not in dispatcher.refuse_stop:
                dispatcher.states[mid] = 0
            if message.data[0] == 1:
                dispatcher.faults[mid] = 0

    dispatcher.send.side_effect = send
    arm._control_modes = None
    arm._kx = SimpleNamespace(get_joint_limits=lambda: [(-1.0, 1.0)] * 7)
    arm._motion_timer = MotionTimer()
    yield arm, dispatcher
    arm._motion_timer.cancel()


def messages(dispatcher):
    return [call.args[0] for call in dispatcher.send.call_args_list]


def enable_in_modes(arm, dispatcher, modes):
    arm.set_control_modes(modes)
    arm.enable()
    dispatcher.send.reset_mock()


@pytest.mark.parametrize(
    "values,arbitration_id,payload",
    [
        ((-12.57, -33.0, 0.0, 0.0, -14.0), 0x0100003D, "0000000000000000"),
        ((12.57, 33.0, 500.0, 5.0, 14.0), 0x01FFFF3D, "ffffffffffffffff"),
        ((0.0, 0.0, 20.0, 1.0, 0.0), 0x017FFF3D, "7fff7fff0a3d3333"),
    ],
)
def test_mit_protocol_golden_frames(device, values, arbitration_id, payload):
    arm, dispatcher = device
    arm._motors[0].set_mit(*values)
    (msg,) = messages(dispatcher)
    assert msg.arbitration_id == arbitration_id
    assert bytes(msg.data) == bytes.fromhex(payload)
    assert msg.is_extended_id and not msg.is_fd


def writes(dispatcher):
    return [m for m in messages(dispatcher) if m.arbitration_id >> 24 not in (17, 24)]


def test_mode_transition_writes_only_changed_modes_without_stopping(device):
    arm, dispatcher = device
    modes = [ControlMode.MIT, ControlMode.CSP] + [ControlMode.PP] * 5
    arm.set_control_modes(modes)
    sent = writes(dispatcher)
    assert [m.arbitration_id for m in sent] == [0x1200FD3D, 0x1200FD3E]
    assert [struct.unpack("<HHI", bytes(m.data)) for m in sent] == [
        (0x7005, 0, 0),
        (0x7005, 0, 5),
    ]
    modes[0] = ControlMode.PP
    snapshot = arm.control_modes
    snapshot[1] = ControlMode.PP
    assert arm.control_modes[:2] == [ControlMode.MIT, ControlMode.CSP]


@pytest.mark.parametrize(
    "modes,error",
    [
        ([ControlMode.PP] * 6, ValueError),
        ([ControlMode.PP] * 6 + ["MIT"], ValidationError),
    ],
)
def test_invalid_modes_do_not_stop_or_reconfigure_any_motor(device, modes, error):
    arm, dispatcher = device
    with pytest.raises(error):
        arm.set_control_modes(modes)
    dispatcher.send.assert_not_called()
    assert arm.control_modes is None


@pytest.mark.parametrize("mode", [None, ControlMode.MIT, ControlMode.CSP])
def test_enable_defaults_to_pp_or_preserves_selected_mode(device, mode):
    arm, dispatcher = device
    if mode is not None:
        arm.set_control_mode(mode)
    dispatcher.reset_mock()
    arm.enable()
    assert arm.control_modes == [mode or ControlMode.PP] * 7
    assert [m.arbitration_id >> 24 for m in writes(dispatcher)] == [3] * 7
    dispatcher.reset_mock()
    assert arm._enable_checked() is False
    arm.set_control_mode(mode or ControlMode.PP)
    assert not writes(dispatcher)


def test_active_mode_change_and_fault_clear_send_no_writes(device):
    arm, dispatcher = device
    dispatcher.states[67] = 2
    with pytest.raises(StateError, match="before changing"):
        arm.set_control_mode(ControlMode.CSP)
    with pytest.raises(StateError, match="before reset_error"):
        arm.reset_error()
    assert not writes(dispatcher)


def test_explicit_clear_while_stopped_and_missing_state(device):
    arm, dispatcher = device
    dispatcher.faults[63] = 1
    with pytest.raises(StateError, match="Motor 63 fault 0x01"):
        arm.enable()
    assert not writes(dispatcher)
    dispatcher.missing.add(67)
    with pytest.raises(TimeoutError, match="Motor 67 drive state"):
        arm.reset_error()
    assert not writes(dispatcher)
    dispatcher.missing.clear()
    arm.reset_error()
    assert [(m.arbitration_id >> 24, bytes(m.data)) for m in writes(dispatcher)] == [
        (4, b"\x01" + bytes(7))
    ] * 7


def test_drive_state_query_requires_new_report_in_same_clock_tick(device, monkeypatch):
    from linkerbot_arm._transport.reception import reception_time
    from linkerbot_arm.arm.a7_lite import motor as lite_motor

    arm, dispatcher = device
    motor = arm._motors[0]
    tick = lite_motor.time.monotonic()
    wall_clock = lite_motor.time.time
    monkeypatch.setattr(
        lite_motor, "time", SimpleNamespace(monotonic=lambda: tick, time=wall_clock)
    )
    with reception_time(tick):
        assert motor._query_drive_state(timeout_s=0) == (False, 0)
        dispatcher.states[61] = 2
        assert motor._query_drive_state(timeout_s=0) == (True, 0)
        dispatcher.missing.add(61)
        with pytest.raises(TimeoutError, match="Motor 61 drive state"):
            motor._query_drive_state(timeout_s=0)


def test_enable_timeout_warns_and_continues_other_motors(device, caplog):
    arm, dispatcher = device
    dispatcher.drop_running.add(62)
    assert arm.enable() is None
    assert [
        (m.arbitration_id >> 24, m.arbitration_id & 0xFF) for m in writes(dispatcher)
    ] == [(3, mid) for mid in range(61, 68)]
    assert "motor 62" in caplog.text
    assert arm._motors[1]._enabled is None
    assert all(m._enabled for m in arm._motors[2:])
    assert not arm._motion_timer._halted


def test_partial_enable_preserves_running_motor_and_enables_remaining(device):
    arm, dispatcher = device
    dispatcher.states[67] = 2
    arm.enable()
    assert [
        (m.arbitration_id >> 24, m.arbitration_id & 0xFF) for m in writes(dispatcher)
    ] == [(3, mid) for mid in range(61, 67)]


@pytest.mark.parametrize(
    "method,kwargs",
    [
        ("set_mits", {"kps": [20.0] * 7, "kds": [1.0] * 7}),
        ("set_csp_angles", {}),
        ("stream_joint_targets", {}),
    ],
)
def test_streaming_requires_matching_explicit_mode(device, method, kwargs):
    arm, dispatcher = device
    with pytest.raises(StateError):
        getattr(arm, method)([0.0] * 7, **kwargs)
    dispatcher.send.assert_not_called()


def test_mit_rejects_legacy_register_angle_command(device):
    arm, dispatcher = device
    arm._control_modes = [ControlMode.MIT] + [ControlMode.PP] * 6
    with pytest.raises(StateError):
        arm._set_angles([0.0] * 7)
    dispatcher.send.assert_not_called()


@pytest.mark.parametrize("bad", [-0.1, 33.1, float("nan"), float("inf")])
def test_invalid_last_csp_speed_sends_no_partial_command(device, bad):
    arm, dispatcher = device
    with pytest.raises(ValidationError):
        arm.set_limit_spds([2.0] * 6 + [bad])
    dispatcher.send.assert_not_called()


@pytest.mark.parametrize(
    "field,bad",
    [
        ("positions", 12.58),
        ("velocities", 33.1),
        ("kps", 501.0),
        ("kds", 5.1),
        ("torques", 14.1),
        ("kps", float("nan")),
    ],
)
def test_invalid_last_mit_joint_sends_no_partial_command(device, field, bad):
    arm, dispatcher = device
    enable_in_modes(arm, dispatcher, [ControlMode.MIT] * 7)
    values = {
        "positions": [0.0] * 7,
        "velocities": [0.0] * 7,
        "kps": [20.0] * 7,
        "kds": [1.0] * 7,
        "torques": [0.0] * 7,
    }
    values[field][-1] = bad
    with pytest.raises(ValidationError):
        arm.set_mits(**values, check_limits=False)
    dispatcher.send.assert_not_called()


def test_csp_stream_and_speed_limit_use_separate_registers(device):
    arm, dispatcher = device
    enable_in_modes(arm, dispatcher, [ControlMode.CSP] * 7)
    arm.set_limit_spds([2.0] * 7)
    arm.set_csp_angles([0.25] * 7)
    assert arm.get_limit_spds() == [2.0] * 7
    assert [struct.unpack("<HHf", bytes(m.data)) for m in messages(dispatcher)] == (
        [(0x7017, 0, 2.0)] * 7 + [(0x7016, 0, 0.25)] * 7
    )
    assert not arm.is_moving()


def test_mixed_stream_enforces_joint_limits_before_any_send(device):
    arm, dispatcher = device
    enable_in_modes(
        arm, dispatcher, [ControlMode.MIT, ControlMode.CSP] + [ControlMode.PP] * 5
    )
    with pytest.raises(ValidationError):
        arm.stream_joint_targets([0.0] * 6 + [1.1])
    dispatcher.send.assert_not_called()


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), 1e100, "invalid"])
@pytest.mark.parametrize("method", ["stream_joint_targets", "set_csp_angles"])
def test_invalid_float32_target_never_partially_sends(device, bad, method):
    arm, dispatcher = device
    modes = [ControlMode.CSP] * 7
    if method == "stream_joint_targets":
        modes[0] = ControlMode.MIT
    enable_in_modes(arm, dispatcher, modes)
    with pytest.raises(ValidationError):
        getattr(arm, method)([0.0] * 6 + [bad], check_limits=False)
    dispatcher.send.assert_not_called()
