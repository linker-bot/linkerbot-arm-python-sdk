"""Drive enable receipts and read-only status with actual four-model decoders."""

import queue
import struct
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

import can
import pytest

from linkerbot_arm import (
    A7,
    H75,
    P7,
    A7lite,
    ArmEnableState,
    CANError,
    ControlMode,
    JointEnableState,
    Pose,
    StateError,
    TimeoutError,
    ValidationError,
)
from linkerbot_arm.arm.a7.motor import A7Motor
from linkerbot_arm.arm.a7_lite.motor import A7liteMotor
from linkerbot_arm.arm.common.model import AngleState
from linkerbot_arm.arm.h75.motor import H75Motor, SensorType
from linkerbot_arm.arm.p7.motor_v2 import MotorV2
from linkerbot_arm.feedback import JointFeedback
from linkerbot_arm.motion_timer import MotionTimer


class DeviceBus:
    """Synchronous emulator: decode each SDK request, deliver genuine replies."""

    def __init__(self):
        self.sent = []
        self.callbacks = []
        self.enabled = dict.fromkeys(range(51, 68), False)
        self.modes = dict.fromkeys(range(51, 68), 6)
        self.missing = set()
        self.missing_mode = set()
        self.drop_enabled = set()
        self.refuse = set()
        self.faults = {}
        self.fail_enable = None
        self.invalid = set()

    def subscribe(self, callback):
        self.callbacks.append(callback)

    def _send_checked(self, message, *, timeout_s=1.0):
        self.send(message)

    def reply(self, mid, payload, *, extended=False):
        for callback in self.callbacks:
            callback(
                can.Message(arbitration_id=mid, data=payload, is_extended_id=extended)
            )

    def send(self, message):
        self.sent.append(message)
        arb, data = message.arbitration_id, bytes(message.data)
        mid = arb & 0xFF if message.is_extended_id else arb
        enable = (
            data == b"\x2a\x01"
            or data == b"\xff" * 7 + b"\xfc"
            or (message.is_extended_id and arb >> 24 == 3)
        )
        if enable:
            if mid == self.fail_enable:
                raise CANError("injected physical send failure")
            self.enabled[mid] = mid not in self.refuse
            return
        if message.is_extended_id:
            comm = arb >> 24
            if comm == 4:
                self.enabled[mid] = False
            elif comm == 24:
                self.lite_report(mid)
            elif comm == 17 and mid not in self.missing_mode:
                self.reply(
                    (17 << 24) | (mid << 8) | 0xFD,
                    struct.pack("<HHI", 0x7005, 0, self.modes[mid]),
                    extended=True,
                )
            elif comm == 18 and data[:2] == b"\x05\x70":
                self.modes[mid] = data[4]
        elif data == b"\x2b":
            if not self.drops(mid):
                self.reply(
                    mid,
                    bytes([0x2B, 9 if mid in self.invalid else int(self.enabled[mid])]),
                )
        elif data == b"\x55" and mid not in self.missing_mode:
            self.reply(mid, bytes([0x55, self.modes[mid]]))
        elif data == b"\xff" * 7 + b"\xfa":
            if not self.drops(mid):
                self.reply(
                    mid,
                    bytes(
                        [
                            1 if self.enabled[mid] else 0,
                            0x80,
                            0,
                            0x80,
                            0,
                            0,
                            self.faults.get(mid, 0),
                            25,
                        ]
                    ),
                )
        elif data in (b"\x2a\x00", b"\xff" * 7 + b"\xfd"):
            self.enabled[mid] = False
        elif len(data) == 2 and data[0] == 7:
            self.modes[mid] = data[1]

    def drops(self, mid):
        return mid in self.missing or (mid in self.drop_enabled and self.enabled[mid])

    def lite_report(self, mid):
        if self.drops(mid):
            return
        state = 1 if mid in self.invalid else 2 if self.enabled[mid] else 0
        self.reply(
            (2 << 24)
            | (state << 22)
            | (self.faults.get(mid, 0) << 16)
            | (mid << 8)
            | 0xFD,
            bytes.fromhex("80008000800000fa"),
            extended=True,
        )


@pytest.fixture(params=[A7, A7lite, P7, H75], ids=lambda cls: cls.__name__)
def device(request):
    cls = request.param
    arm, bus = cls.__new__(cls), DeviceBus()
    arm._can_dispatcher = bus
    arm._closed = arm._closing = arm._polling = False
    arm._motion_timer = MotionTimer()
    arm._control_mode = ControlMode.PP
    arm._control_modes = None
    if cls is H75:
        arm._verified_control_modes = [None] * 7
    arm._kx = SimpleNamespace(get_joint_limits=lambda: [(-2, 2)] * 7)
    types = [H75Motor if cls is H75 else A7liteMotor if cls is A7lite else A7Motor] * 7
    if cls is P7:
        types[5:] = [MotorV2] * 2
    arm._motors = [kind(mid, bus) for kind, mid in zip(types, range(61, 68))]
    stamp = time.monotonic()
    for motor in arm._motors:
        motor._enabled = False
        motor._angle = motor._control_angle = AngleState(angle=0, timestamp=time.time())
        motor._feedback = JointFeedback(0, 0, 0, stamp, stamp, stamp)
        if isinstance(motor, A7liteMotor):
            bus.modes[motor._id] = 1
        if isinstance(motor, H75Motor):
            motor._consume_poll(SensorType.POSITION, bytes(4))
    yield arm, bus
    arm._motion_timer.cancel()


def drive_status(arm, bus):
    if isinstance(arm, A7lite):
        for motor in arm._motors:
            bus.lite_report(motor._id)
    # A short timeout can expire before send on a coarse host clock, even
    # with synchronous fake replies. These checks exercise reply contents.
    return arm.get_enable_state(timeout=0.1)


def test_read_only_status_disabled_enabled_and_partial(device):
    arm, bus = device
    assert drive_status(arm, bus).state == "disabled"
    assert isinstance(arm.get_enable_state(refresh=False), ArmEnableState)
    bus.enabled[61] = True
    status = drive_status(arm, bus)
    assert status.state == "partial"
    assert status.joints[0].enabled is True
    assert all(isinstance(joint, JointEnableState) for joint in status.joints)
    assert [joint.motor_id for joint in status.joints] == list(range(61, 68))
    assert status.is_fresh()
    for mid in bus.enabled:
        bus.enabled[mid] = True
    assert drive_status(arm, bus).state == "enabled"
    assert all(bytes(msg.data) in (b"\x2b", b"\xff" * 7 + b"\xfa") for msg in bus.sent)


def test_unknown_cached_flags_never_count_as_feedback(device):
    arm, bus = device
    for motor in arm._motors:
        motor._enabled = True
    assert arm.get_enable_state(refresh=False).state == "unknown"
    assert not bus.sent
    bus.missing.add(63)
    state = drive_status(arm, bus)
    assert state.state == "unknown"
    assert state.joints[2].enabled is None and state.joints[2].error
    assert all(joint.enabled is False for joint in state.joints[3:])


def test_enable_confirmation_failure_continues_later_healthy_motors(device, caplog):
    arm, bus = device
    bus.drop_enabled.add(63)
    assert arm.enable() is None
    assert "motor 63" in caplog.text and "J3" in caplog.text
    assert all(bus.enabled[mid] for mid in range(61, 68))
    assert arm._motors[2]._enabled is None
    assert all(motor._enabled for motor in arm._motors[3:])
    # The warning never rolls back healthy axes or latches a software stop.
    assert not arm.is_software_stopped()
    assert not any(
        bytes(msg.data) == b"\x2a\x00"
        or (msg.is_extended_id and msg.arbitration_id >> 24 == 4)
        for msg in bus.sent
    )
    # An individual healthy joint still accepts commands; whole-arm admission
    # correctly requires all axes rather than pretending a missing axis is ready.
    arm.set_joint_angles({7: 0.01})
    with pytest.raises(StateError, match="63"):
        arm._require_direct_target()
    assert arm.get_enable_state(timeout=0.005).joints[2].enabled is None


def test_refused_enable_is_warning_and_measured_disabled(device, caplog):
    arm, bus = device
    bus.refuse.add(63)
    arm.enable()
    assert "motor 63" in caplog.text
    assert not arm._motors[2]._enabled
    assert all(motor._enabled for motor in arm._motors[3:])
    assert drive_status(arm, bus).state == "partial"


def test_send_failure_still_raises(device):
    arm, bus = device
    bus.fail_enable = 63
    with pytest.raises(CANError, match="physical send"):
        arm.enable()


def test_stop_query_is_cache_only_and_enable_keeps_latch(device):
    arm, bus = device
    assert not arm.is_software_stopped() and not bus.sent
    arm._motion_timer._halted = True
    assert arm.is_software_stopped() and not bus.sent
    arm.enable()
    assert arm.is_software_stopped()


def test_stale_samples_keep_receive_time_and_are_not_current(device):
    arm, bus = device
    arm.get_enable_state(timeout=0.01)
    for motor in arm._motors:
        motor._enable_feedback = JointEnableState(motor._id, True, time.monotonic() - 2)
    before = len(bus.sent)
    first = arm.get_enable_state(refresh=False)
    second = arm.get_enable_state(refresh=False)
    assert not first.is_fresh() and first.state == "unknown"
    assert first.joints[0].received_at == second.joints[0].received_at
    assert len(bus.sent) == before


@pytest.mark.parametrize("failure", ["_closed", "_closing", "_bus_error"])
def test_disconnected_status_returns_unknown_without_bus_io(device, failure):
    arm, bus = device
    arm.get_enable_state(timeout=0.01)
    before = len(bus.sent)
    setattr(arm, failure, True)
    state = arm.get_enable_state()
    assert not state.connected and state.state == "unknown"
    assert all(joint.enabled is None for joint in state.joints)
    assert len(bus.sent) == before


@pytest.mark.parametrize("timeout", [True, 0, -1, float("nan"), float("inf"), "1"])
def test_invalid_query_arguments_do_not_send(device, timeout):
    arm, bus = device
    with pytest.raises(ValidationError):
        arm.get_enable_state(timeout=timeout)
    assert not bus.sent


def test_cache_does_not_update_stop_state_or_target(device):
    arm, bus = device
    arm._motion_timer._halted = True
    original = [motor._control_angle for motor in arm._motors]
    arm.get_enable_state(timeout=0.01)
    assert arm.is_software_stopped()
    assert [motor._control_angle for motor in arm._motors] == original


def test_no_initial_enable_reply_still_processes_all_axes(device, caplog, monkeypatch):
    arm, bus = device
    bus.missing.add(63)
    if isinstance(arm, H75):
        for motor in arm._motors:
            read = motor._read_enabled
            monkeypatch.setattr(motor, "_read_enabled", lambda read=read: read(0.005))
    arm.enable()
    assert "motor 63" in caplog.text
    assert arm._motors[2]._enabled is None
    assert all(motor._enabled for motor in arm._motors[3:])
    assert all(bus.enabled[mid] for mid in range(61, 68))


def test_unavailable_mode_does_not_reconfigure_an_unknown_drive(
    device, caplog, monkeypatch
):
    arm, bus = device
    if not isinstance(arm, (H75, A7lite)):
        pytest.skip("Only H75 and A7lite have drive-state preflight")
    bus.missing.add(63)
    motor = arm._motors[2]
    if isinstance(arm, H75):
        read = motor._read_enabled
        monkeypatch.setattr(motor, "_read_enabled", lambda: read(0.005))
        query_name = "_read_control_mode"
    else:
        query_name = "_read_run_mode"

    def no_mode():
        raise TimeoutError("mode reply missing")

    monkeypatch.setattr(motor, query_name, no_mode)
    arm.enable()
    assert not bus.enabled[63]
    assert all(bus.enabled[mid] for mid in (61, 62, 64, 65, 66, 67))
    assert "mode reply missing" in caplog.text


def test_invalid_enable_reply_is_unknown_and_not_success(device, caplog):
    arm, bus = device
    bus.invalid.add(63)
    state = arm.get_enable_state(timeout=0.005)
    assert state.joints[2].enabled is None
    assert state.joints[2].error
    arm.enable()
    assert "motor 63" in caplog.text
    assert not arm._motors[2]._enabled
    assert all(motor._enabled for motor in arm._motors[3:])


@pytest.mark.parametrize(
    "device", [A7, P7, H75], indirect=True, ids=["A7", "P7", "H75"]
)
def test_status_timeout_does_not_erase_observed_disable(device):
    arm, bus = device
    arm.enable()
    joints = (3, 7) if isinstance(arm, P7) else (3,)
    for joint in joints:
        bus.enabled[60 + joint] = False
    observed = drive_status(arm, bus)
    for joint in joints:
        assert observed.joints[joint - 1].enabled is False
        bus.missing.add(60 + joint)

    refreshed = drive_status(arm, bus)
    cached = arm.get_enable_state(refresh=False)
    for joint in joints:
        assert refreshed.joints[joint - 1].enabled is None
        assert cached.joints[joint - 1] == observed.joints[joint - 1]
        with pytest.raises(StateError, match=f"J{joint}.*not enabled"):
            arm.set_joint_angles({joint: 0.15})
    arm.set_joint_angles({4: 0.15})


def test_invalid_status_blocks_previously_enabled_joint(device):
    arm, bus = device
    arm.enable()
    bus.invalid.add(63)
    assert drive_status(arm, bus).joints[2].enabled is None
    cached = arm.get_enable_state(refresh=False).joints[2]
    assert cached.enabled is None and cached.received_at is not None
    with pytest.raises(StateError, match="J3.*no confirmation"):
        arm.set_joint_angles({3: 0.15})
    arm.set_joint_angles({4: 0.15})


@pytest.mark.parametrize("device", [A7], indirect=True, ids=["A7"])
def test_older_enabled_reply_cannot_replace_newer_disabled_status(device):
    from linkerbot_arm._transport.reception import reception_time

    arm, bus = device
    arm.enable()
    bus.enabled[63] = False
    observed = drive_status(arm, bus).joints[2]
    assert observed.enabled is False
    # Make the injected frame strictly older even with a coarse host clock.
    with reception_time(observed.received_at - 0.001):
        bus.reply(63, b"\x2b\x01")
    assert arm.get_enable_state(refresh=False).joints[2] == observed
    with pytest.raises(StateError, match="J3.*not enabled"):
        arm.set_joint_angles({3: 0.15})


@pytest.mark.parametrize("device", [A7], indirect=True, ids=["A7"])
def test_status_query_queue_full_reports_only_affected_axis(device, monkeypatch):
    arm, bus = device
    send = bus.send

    def reject_one_read(message):
        if message.arbitration_id == 63 and bytes(message.data) == b"\x2b":
            raise queue.Full()
        send(message)

    monkeypatch.setattr(bus, "send", reject_one_read)
    state = drive_status(arm, bus)
    assert state.state == "unknown"
    assert state.joints[2].enabled is None and "queue is full" in state.joints[2].error
    assert all(joint.enabled is False for joint in state.joints[3:])


@pytest.mark.parametrize("device", [A7, P7], indirect=True, ids=["A7", "P7"])
def test_closed_arm_rejects_move_l_before_planning(device, monkeypatch):
    arm, bus = device
    arm.enable()

    def unexpected_fk(_):
        pytest.fail("Closed arm started a Cartesian plan")

    monkeypatch.setattr(arm._kx, "forward_kinematics", unexpected_fk, raising=False)
    arm._on_bus_error(CANError("injected disconnect"))
    bus.sent.clear()
    with pytest.raises(StateError, match="connection"):
        arm.move_l(Pose(x=0, y=0, z=0, rx=0, ry=0, rz=0), current_angles=[0.0] * 7)
    assert not bus.sent and not arm.is_moving()


def test_new_status_protocols_preserve_fault_errors(device):
    arm, bus = device
    if not isinstance(arm, (A7lite, P7)):
        pytest.skip("Register enable replies do not carry faults")
    mid = 66 if isinstance(arm, P7) else 63
    bus.faults[mid] = 1
    with pytest.raises(StateError, match=f"Motor {mid} fault"):
        arm.enable()


def test_h75_brakes_only_release_the_confirmed_joint(device, caplog):
    arm, bus = device
    if not isinstance(arm, H75):
        pytest.skip("H75 brake protocol")
    bus.drop_enabled.add(61)
    arm.enable()
    releases = [
        msg.arbitration_id for msg in bus.sent if bytes(msg.data) == b"\xf4\x01"
    ]
    assert releases == [62]
    assert "motor 61" in caplog.text
    assert all(motor._enabled for motor in arm._motors[1:])


@pytest.mark.parametrize("device", [H75], indirect=True, ids=["H75"])
@pytest.mark.parametrize("disabled_during_send", [False, True])
def test_h75_brake_release_orders_disabled_replies_in_one_clock_tick(
    device, monkeypatch, disabled_during_send
):
    from linkerbot_arm._transport.reception import reception_time
    from linkerbot_arm.arm.h75 import motor as h75_motor

    arm, bus = device
    motor = arm._motors[0]
    tick = time.monotonic()
    monkeypatch.setattr(h75_motor, "time", SimpleNamespace(monotonic=lambda: tick))
    send = bus.send

    def send_with_disabled_reply(message):
        send(message)
        if disabled_during_send and bytes(message.data) == b"\xf4\x01":
            bus.reply(61, b"\x2b\x00")

    monkeypatch.setattr(bus, "send", send_with_disabled_reply)
    with reception_time(tick):
        bus.reply(61, b"\x2b\x00")
        bus.reply(61, b"\x2b\x01")
        motor.release_brake()
        assert motor._brake_release_sent is not disabled_during_send
        bus.reply(61, b"\x2b\x00")
        assert not motor._brake_release_sent


@pytest.mark.parametrize("device", [H75], indirect=True, ids=["H75"])
def test_h75_invalidated_enable_feedback_defers_only_its_brake(device, monkeypatch):
    arm, bus = device
    send = bus.send

    def report_invalid_j1_during_j2_enable(message):
        send(message)
        if message.arbitration_id == 62 and bytes(message.data) == b"\x2a\x01":
            bus.reply(61, b"\x2b\x09")

    monkeypatch.setattr(bus, "send", report_invalid_j1_during_j2_enable)
    arm.enable()
    assert [
        msg.arbitration_id for msg in bus.sent if bytes(msg.data) == b"\xf4\x01"
    ] == [62]
    assert all(bus.enabled[mid] for mid in range(61, 68))


def test_p7_v2_confirmation_timeout_does_not_skip_last_joint(device, caplog):
    arm, bus = device
    if not isinstance(arm, P7):
        pytest.skip("Mixed P7 V1/V2 enable protocols")
    bus.drop_enabled.add(66)
    arm.enable()
    assert arm._motors[5]._enabled is None
    assert arm._motors[6]._enabled
    assert "J6 motor 66" in caplog.text


def test_buffered_old_reply_cannot_satisfy_fresh_query(device, monkeypatch):
    from linkerbot_arm._transport.reception import reception_time

    arm, bus = device
    reply = bus.reply
    old_received = time.monotonic() - 1

    def delayed(mid, payload, *, extended=False):
        with reception_time(old_received):
            reply(mid, payload, extended=extended)

    monkeypatch.setattr(bus, "reply", delayed)
    state = arm.get_enable_state(timeout=0.005)
    assert state.state == "unknown"
    assert all(joint.enabled is None and joint.error for joint in state.joints)


def test_mode_preflight_rejects_active_mismatch_before_any_actuator_write(device):
    arm, bus = device
    if not isinstance(arm, (H75, A7lite)):
        pytest.skip("H75/A7lite mode admission")
    bus.enabled[67] = True
    bus.modes[61] = bus.modes[67] = 3 if isinstance(arm, H75) else 5
    with pytest.raises(StateError, match="disable before changing control mode"):
        arm.enable()
    for message in bus.sent:
        data = bytes(message.data)
        assert data in (b"\x2b", b"\x55") or message.arbitration_id >> 24 in (17, 24)
    assert bus.enabled[67] and not bus.enabled[61]


@pytest.mark.parametrize("device", [A7, P7], indirect=True, ids=["A7", "P7"])
def test_confirmation_wait_does_not_block_healthy_heartbeat(device):
    from linkerbot_transport import SendReceipt, TransmitArbiter

    from linkerbot_arm._transport.targets import TargetQueueMixin

    class QueuedBus(TargetQueueMixin, DeviceBus):
        def __init__(self):
            DeviceBus.__init__(self)
            self._init_target_queue()
            self.waiting = threading.Event()
            self._tx = TransmitArbiter(
                lambda work: self._dispatch_arm_work(work, self.deliver)
            )
            self._tx.open(generation=1)

        def send(self, message):
            self._tx.submit_fifo(message, endpoint_id="arm")

        def _submit_target_frames(self, frames, **options):
            return self._tx.submit_fifo_batch(frames, endpoint_id="arm", **options)

        def deliver(self, message):
            DeviceBus.send(self, message)
            if message.arbitration_id == 63 and bytes(message.data) == b"\x2b":
                self.waiting.set()
            return SendReceipt.completed()

    arm, old_bus = device
    bus = QueuedBus()
    bus.callbacks = old_bus.callbacks
    bus.drop_enabled.add(63)
    arm._can_dispatcher = bus
    for motor in arm._motors:
        motor._dispatcher = bus
    errors = []

    def enable():
        try:
            arm.enable()
        except BaseException as error:
            errors.append(error)

    worker = threading.Thread(target=enable)
    worker.start()
    try:
        assert bus.waiting.wait(2)
        assert bus._target_lock.acquire(blocking=False)
        bus._target_lock.release()
        assert arm._motors[-1]._enabled
        if isinstance(arm, P7):
            motor = arm._motors[-1]
            motor._control_angle.timestamp = 0
            motor._feedback_interval = 0.003
            motor._heartbeat_once(None)
            assert motor._heartbeat_receipt is not None
            motor._heartbeat_receipt.result(timeout=1)
        worker.join(3)
        assert not worker.is_alive() and not errors
        assert arm._motors[2]._enabled is None
        assert arm._motors[-1]._enabled
    finally:
        worker.join(3)
        bus._tx.close()


def is_position(message):
    data = bytes(message.data)
    if message.is_extended_id:
        return message.arbitration_id >> 24 == 18 and data[:2] == b"\x16\x70"
    return (
        len(data) == 5
        and data[0] == 0x0A
        or (len(data) == 8 and data[:7] != b"\xff" * 7)
    )


def test_partial_enable_admits_only_selected_healthy_positions(device, monkeypatch):
    arm, bus = device
    bus.drop_enabled.add(63)
    if isinstance(arm, H75):
        for motor in arm._motors:
            read = motor._read_enabled
            monkeypatch.setattr(motor, "_read_enabled", lambda read=read: read(0.01))
    arm.enable()
    status = drive_status(arm, bus)
    assert status.joints[3].motion_ready
    assert not status.joints[2].motion_ready
    assert status.joints[2].motion_blocked_by == "enable_unconfirmed"

    bus.sent.clear()
    pose = Pose(x=0, y=0, z=0, rx=0, ry=0, rz=0)
    for action in (
        lambda: arm.set_angles([0.0] * 7),
        lambda: arm.move_j([0.0] * 7),
        lambda: arm.move_p(pose),
        lambda: arm.move_l(pose),
        lambda: arm.set_joint_angles({4: 0.15, 3: 0.2}),
    ):
        with pytest.raises(StateError, match="J3 motor 63"):
            action()
        assert not bus.sent
    for targets in ({}, {True: 0.1}, {0: 0.0}, {8: 0.1}, {4: float("nan")}, {4: 2.5}):
        with pytest.raises(ValidationError):
            arm.set_joint_angles(targets)
    assert not bus.sent
    arm.set_joint_angles({4: 0.15})
    (position,) = bus.sent
    assert (position.arbitration_id & 0xFF) == 64 and is_position(position)
    assert arm._motors[3].control_angle.angle == pytest.approx(0.15)


def test_enable_and_disable_writes_invalidate_old_drive_status(device, monkeypatch):
    arm, bus = device
    motor = arm._motors[-1]
    arm.enable()
    assert drive_status(arm, bus).joints[-1].enabled is True
    enable = motor._request_enable if isinstance(arm, H75) else motor.enable
    enable()
    sample = arm.get_enable_state(refresh=False).joints[-1]
    assert sample.enabled is None and sample.received_at is None

    assert drive_status(arm, bus).joints[-1].enabled is True
    if isinstance(arm, H75):
        bus.missing.add(motor._id)
        read = motor._read_enabled
        monkeypatch.setattr(motor, "_read_enabled", lambda: read(0.005))
        with pytest.raises(TimeoutError):
            motor.disable()
    else:
        motor.disable()
    sample = arm.get_enable_state(refresh=False).joints[-1]
    assert sample.enabled is None and sample.received_at is None
    assert not motor._enable_pending


@pytest.mark.parametrize("device", [A7lite], indirect=True, ids=["A7lite"])
def test_lite_refresh_waits_for_existing_reports_without_writing(device):
    arm, bus = device
    assert arm.get_enable_state(timeout=0.005).state == "unknown"
    assert not bus.sent
    with ThreadPoolExecutor(max_workers=1) as threads:
        waiting = threads.submit(arm.get_enable_state, timeout=0.1)
        for mid in range(61, 68):
            bus.enabled[mid] = True
            bus.lite_report(mid)
        assert waiting.result(timeout=0.5).state == "enabled"
    assert not bus.sent


def test_enable_while_stopped_skips_axis_without_position_feedback(device, monkeypatch):
    arm, bus = device
    motor = arm._motors[2]
    motor._feedback = JointFeedback()
    del motor._angle
    bus.missing.add(63)
    if isinstance(arm, H75):
        motor._motion_feedback.pop(SensorType.POSITION)
        read = motor._read_enabled
        monkeypatch.setattr(motor, "_read_enabled", lambda: read(0.01))

    arm.emergency_stop()  # All drives are disabled before this enable attempt.
    arm.enable()

    assert arm.is_software_stopped()
    assert not bus.enabled[63]
    assert all(bus.enabled[mid] for mid in (61, 62, 64, 65, 66, 67))
    assert not any(m.arbitration_id & 0xFF == 63 and is_position(m) for m in bus.sent)


@pytest.mark.parametrize("device", [A7lite, H75], indirect=True, ids=["A7lite", "H75"])
def test_enabled_axis_with_missing_mode_is_not_assumed_ready(device, monkeypatch):
    arm, bus = device
    if isinstance(arm, H75):
        motor = arm._motors[2]
        read = motor._read_control_mode
        monkeypatch.setattr(motor, "_read_control_mode", lambda: read(0.02))
    arm.enable()
    bus.missing_mode.add(63)
    arm.enable()
    result = drive_status(arm, bus)
    assert result.state == "enabled"
    assert result.joints[2].motion_blocked_by == "mode_unknown"
    assert result.joints[3].motion_ready
    if isinstance(arm, A7lite):
        assert arm.control_modes[2:4] == [None, ControlMode.PP]
    bus.sent.clear()
    with pytest.raises(StateError, match="J3.*mode is unknown"):
        arm.set_joint_angles({3: 0.15})
    assert not bus.sent
    arm.set_joint_angles({4: 0.15})
    bus.sent.clear()
    with pytest.raises(StateError, match=r"hold unconfirmed.*J3 \(CAN ID 63\).*mode"):
        arm.emergency_stop()
    assert set(m.arbitration_id & 0xFF for m in bus.sent if is_position(m)) == {
        61,
        62,
        64,
        65,
        66,
        67,
    }
    assert arm.is_software_stopped()


@pytest.mark.parametrize("device", [A7lite, H75], indirect=True, ids=["A7lite", "H75"])
def test_explicit_mode_switch_reports_missing_readback(device, monkeypatch):
    arm, bus = device
    motor = arm._motors[2]
    set_mode = motor.set_control_mode

    def write_then_drop_reply(mode):
        set_mode(mode)
        bus.missing_mode.add(motor._id)

    monkeypatch.setattr(motor, "set_control_mode", write_then_drop_reply)
    if isinstance(arm, H75):
        read = motor._read_control_mode
        monkeypatch.setattr(motor, "_read_control_mode", lambda: read(0.02))
    with pytest.raises(TimeoutError):
        arm.set_control_mode(ControlMode.CSP)
    assert arm._joint_mode(1) is ControlMode.CSP
    assert arm._joint_mode(2) is None


def test_software_stop_interrupts_missing_reply_and_holds_possible_axis(
    device, monkeypatch
):
    arm, bus = device
    bus.drop_enabled.add(63)
    waiting = threading.Event()
    original_send = bus.send
    missing_queries = []

    def observe(message):
        original_send(message)
        if (
            bus.enabled[63]
            and (message.arbitration_id & 0xFF) == 63
            and (bytes(message.data) == b"\x2b" or message.arbitration_id >> 24 == 24)
        ):
            missing_queries.append(message)
            waiting.set()

    monkeypatch.setattr(bus, "send", observe)
    with ThreadPoolExecutor(max_workers=1) as threads:
        enabling = threads.submit(arm.enable)
        assert waiting.wait(2)
        arm.emergency_stop()
        with pytest.raises(StateError, match="interrupted by software stop"):
            enabling.result(timeout=0.2)
    assert arm.is_software_stopped()
    assert len(missing_queries) == 1
    assert bus.enabled[63] and any(
        m.arbitration_id & 0xFF == 63 and is_position(m) for m in bus.sent
    )
    assert not any(
        bytes(m.data) == b"\x2a\x00" or m.arbitration_id >> 24 == 4 for m in bus.sent
    )
    if isinstance(arm, (A7lite, H75)):
        assert not bus.enabled[64]  # Sequential enable did not reach J4.
    with pytest.raises(StateError, match="resume"):
        arm.set_joint_angles({1: 0.15})


@pytest.mark.parametrize("device", [A7], indirect=True, ids=["A7"])
def test_stop_cancels_unstarted_enable_without_cancelling_other_work(
    device, monkeypatch
):
    from linkerbot_transport import SendReceipt, TransmitArbiter

    from linkerbot_arm._transport.targets import TargetQueueMixin

    class BlockedBus(TargetQueueMixin, DeviceBus):
        def __init__(self):
            DeviceBus.__init__(self)
            self._init_target_queue()
            self.entered = threading.Event()
            self.release = threading.Event()
            self.queued_enable = threading.Event()
            self._tx = TransmitArbiter(
                lambda work: self._dispatch_arm_work(work, self.deliver)
            )
            self._tx.open(generation=1)

        def send(self, message):
            self._tx.submit_fifo(message, endpoint_id="arm")

        def _submit_target_frames(self, frames, **options):
            frames = tuple(frames)
            receipt = self._tx.submit_fifo_batch(frames, endpoint_id="arm", **options)
            candidate = getattr(frames[0], "frame", None)
            if candidate is not None and candidate.arbitration_id == 62:
                if bytes(candidate.data) == b"\x2a\x01":
                    self.queued_enable.set()
            return receipt

        def deliver(self, message):
            if bytes(message.data) == b"block":
                self.entered.set()
                assert self.release.wait(2)
            DeviceBus.send(self, message)
            return SendReceipt.completed()

    arm, old_bus = device
    bus = BlockedBus()
    bus.callbacks = old_bus.callbacks
    arm._can_dispatcher = bus
    for motor in arm._motors:
        motor._dispatcher = bus
    second = arm._motors[1]
    enable = second.enable

    def queue_behind_unrelated_work():
        bus.send(can.Message(arbitration_id=1, data=b"block", is_extended_id=False))
        assert bus.entered.wait(1)
        bus.send(can.Message(arbitration_id=1, data=b"read", is_extended_id=False))
        enable()

    monkeypatch.setattr(second, "enable", queue_behind_unrelated_work)
    try:
        with ThreadPoolExecutor(max_workers=2) as threads:
            enabling = threads.submit(arm.enable)
            try:
                assert bus.queued_enable.wait(2)
                stopping = threads.submit(arm.emergency_stop)
                with pytest.raises(StateError, match="interrupted by software stop"):
                    enabling.result(timeout=0.3)
            finally:
                bus.release.set()
            stopping.result(timeout=1)
        assert bus.enabled[61] and not any(bus.enabled[i] for i in range(62, 68))
        assert [bytes(m.data) for m in bus.sent if m.arbitration_id == 1] == [
            b"block",
            b"read",
        ]
        assert {m.arbitration_id for m in bus.sent if is_position(m)} == {61}
    finally:
        bus.release.set()
        bus._tx.close()
