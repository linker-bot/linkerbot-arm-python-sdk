"""Lifecycle receipts and device readback through both real virtual-CAN workers."""

import threading
import time
import uuid
from types import SimpleNamespace

import can
import pytest

from linkerbot_arm import CANError, ControlMode, Pose, StateError, TimeoutError
from linkerbot_arm._transport.can import ManagedCANDispatcher
from linkerbot_arm.arm.h75 import H75Motor
from linkerbot_arm.comm.can import CANMessageDispatcher
from linkerbot_arm.exceptions import _EnableRollbackUnconfirmed
from tests.arm.h75.test_h75 import arm as arm
from tests.arm.h75.test_h75 import configure
from tests.test_motion_batches import QueuedDispatcher


@pytest.fixture(params=["dispatcher", "cantransport"])
def connected(request, arm, monkeypatch):
    configure(arm, enable=False)
    name = "h75-lifecycle-" + uuid.uuid4().hex
    peer = can.Bus(interface="virtual", channel=name)

    def fault(error):
        arm._on_bus_error(error)
        arm._motion_timer.cancel()

    adapter = (
        CANMessageDispatcher(name, "virtual", on_bus_error=fault)
        if request.param == "dispatcher"
        else ManagedCANDispatcher(name, "virtual", "h75", "left", fault)
    )
    dispatcher = (
        adapter if request.param == "dispatcher" else adapter._transport._dispatcher
    )
    seen, enabled, modes = [], {}, {}
    state = SimpleNamespace(
        fail=None,
        refuse_enable=False,
        drop_enable_reply=False,
        drop_enabled_reply_for=set(),
        enabled=enabled,
        positions={},
        missing_position=set(),
        drop_drive_on_hold=set(),
        missing=None,
    )
    stopped = threading.Event()
    send = dispatcher._bus.send

    def fail_selected(message, *a, **k):
        if state.fail == (message.arbitration_id, bytes(message.data)):
            raise can.CanOperationError("injected physical send failure")
        return send(message, *a, **k)

    monkeypatch.setattr(dispatcher._bus, "send", fail_selected)

    def device():
        while not stopped.is_set():
            message = peer.recv(0.01)
            if message is None:
                continue
            data = bytes(message.data)
            seen.append((message.arbitration_id, data))
            if len(data) == 2 and data[0] == 0x2A:
                enabled[message.arbitration_id] = 0 if state.refuse_enable else data[1]
            elif len(data) == 2 and data[0] == 0x07:
                modes[message.arbitration_id] = data[1]
            elif data == b"\x55":
                peer.send(
                    can.Message(
                        arbitration_id=message.arbitration_id,
                        is_extended_id=False,
                        data=bytes([0x55, modes.get(message.arbitration_id, 6)]),
                    )
                )
            elif data == b"\x2b":
                value = enabled.get(message.arbitration_id, 0)
                drop = value and (
                    state.drop_enable_reply
                    or message.arbitration_id in state.drop_enabled_reply_for
                )
                if message.arbitration_id != state.missing and not drop:
                    peer.send(
                        can.Message(
                            arbitration_id=message.arbitration_id,
                            is_extended_id=False,
                            data=bytes([0x2B, value]),
                        )
                    )
            elif (
                data == b"\x06" and message.arbitration_id not in state.missing_position
            ):
                peer.send(
                    can.Message(
                        arbitration_id=message.arbitration_id,
                        is_extended_id=False,
                        data=b"\x06"
                        + state.positions.get(message.arbitration_id, bytes(4)),
                    )
                )
            elif (
                data[:1] == b"\x0a"
                and message.arbitration_id in state.drop_drive_on_hold
            ):
                enabled[message.arbitration_id] = 0

    worker = threading.Thread(target=device)
    worker.start()
    arm._can_dispatcher = adapter
    for motor in arm._motors:
        motor._dispatcher = adapter
        adapter.subscribe(motor._on_message)
    original_read = H75Motor._read_enabled
    monkeypatch.setattr(
        H75Motor, "_read_enabled", lambda self, timeout_s=1: original_read(self, 0.05)
    )
    try:
        yield arm, adapter, dispatcher, state, seen
    finally:
        adapter.stop()
        stopped.set()
        worker.join(1)
        peer.shutdown()
        assert not worker.is_alive()
        assert not adapter._tx.get_health().running


def test_enable_readback_precedes_every_brake_release(connected):
    arm, _, _, _, seen = connected
    arm.enable()
    for mid in (61, 62):
        enable = seen.index((mid, b"\x2a\x01"))
        assert (
            enable < seen.index((mid, b"\x2b"), enable) < seen.index((mid, b"\xf4\x01"))
        )
    assert all(m.enabled for m in arm._motors)
    arm.disable()
    assert all(not m.enabled for m in arm._motors)


def test_enable_send_failure_never_releases_brakes(connected):
    arm, _, _, state, seen = connected
    state.fail = (61, b"\x2a\x01")
    with pytest.raises(CANError):
        arm.enable()
    assert not any(data == b"\xf4\x01" for _, data in seen)
    assert [(mid, frame) for mid, frame in seen if frame == b"\x2a\x00"] == [
        (61, b"\x2a\x00")
    ]
    assert arm._control_mode is None
    assert all(not m.enabled for m in arm._motors)


def test_fatal_tx_callback_does_not_block_checked_send_on_motion_lock(connected):
    arm, adapter, dispatcher, state, _ = connected
    state.fail = (61, b"\x2a\x01")
    adapter.MAX_CONSECUTIVE_ERRORS = 1
    dispatcher._max_consecutive_errors = 1
    started = time.monotonic()
    with pytest.raises(_EnableRollbackUnconfirmed, match="joint 1 brake") as failure:
        arm.enable()
    assert isinstance(failure.value.__cause__, CANError)
    assert time.monotonic() - started < 0.5


def test_repeated_enable_is_read_only_and_partial_enable_recovers(connected):
    arm, _, _, state, seen = connected
    arm.enable()
    seen.clear()
    assert arm._enable_checked() is False
    assert len(seen) == 14 and {data for _, data in seen} == {b"\x2b", b"\x55"}

    arm._motors[0].disable()
    seen.clear()
    arm.enable()
    assert [(mid, data) for mid, data in seen if data == b"\x2a\x01"] == [
        (61, b"\x2a\x01")
    ]
    assert not any(data == b"\x2a\x00" for _, data in seen)


@pytest.mark.parametrize("failure", ["nack", "read_timeout"])
def test_missing_confirmation_warns_and_continues_without_brake_release(
    connected, failure, caplog
):
    arm, _, _, state, seen = connected
    state.refuse_enable = failure == "nack"
    state.drop_enable_reply = failure == "read_timeout"
    assert arm.enable() is None
    assert not any(data == b"\xf4\x01" for _, data in seen)
    assert not any(data == b"\x2a\x00" for _, data in seen)
    assert [mid for mid, data in seen if data == b"\x2a\x01"] == list(range(61, 68))
    assert all(not motor._enabled for motor in arm._motors)
    assert all(f"motor {mid}" in caplog.text for mid in range(61, 68))


@pytest.mark.parametrize("inactive_id", [None, 63])
def test_enable_retry_holds_then_releases_only_the_missed_brake(connected, inactive_id):
    arm, _, _, state, seen = connected
    state.drop_enabled_reply_for = {61}
    state.positions[61] = b"\x01" + bytes(3)  # Fresh position differs from cached zero.
    arm.enable()
    assert state.enabled[61] == 1
    assert [(mid, payload) for mid, payload in seen if payload[:1] == b"\xf4"] == [
        (62, b"\xf4\x01")
    ]
    state.drop_enabled_reply_for.clear()
    if inactive_id is not None:
        state.enabled[inactive_id] = 0
    seen.clear()

    arm.enable()

    assert [
        (mid, payload)
        for mid, payload in seen
        if payload[:1] in (b"\x06", b"\x0a", b"\xf4")
    ] == [
        (61, b"\x06"),
        (61, b"\x0a" + state.positions[61]),
        (61, b"\xf4\x01"),
    ]
    assert [mid for mid, payload in seen if payload == b"\x2a\x01"] == (
        [] if inactive_id is None else [inactive_id]
    )
    assert not any(payload == b"\x2a\x00" for _, payload in seen)
    assert arm.get_enable_state().state == "enabled"
    arm.set_angles([0.1] * 7)
    arm._can_dispatcher._last_target_receipt.result(timeout=1)


@pytest.mark.parametrize("mode", [ControlMode.PP, ControlMode.CSP])
def test_enabled_drives_without_brake_command_cannot_admit_motion(connected, mode):
    arm, _, _, state, seen = connected
    arm.set_control_mode(mode)
    state.enabled.update(dict.fromkeys(range(61, 68), 1))
    assert all(motor._read_enabled() for motor in arm._motors)
    assert arm.get_enable_state().state == "enabled"
    pose = Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0)
    seen.clear()
    for operation in (
        lambda: arm.set_angles([0.1] * 7),
        lambda: arm.move_j([0.1] * 7),
        lambda: arm.move_p(pose),
        lambda: arm.move_l(pose),
        arm.home,
    ):
        with pytest.raises(StateError, match="J1, J2.*brake release"):
            operation()
    assert not any(payload[:1] in (b"\x0a", b"\xf4") for _, payload in seen)

    arm.emergency_stop()
    with pytest.raises(StateError, match="brake release"):
        arm.resume()
    assert arm.is_software_stopped()
    arm.enable()
    assert arm.is_software_stopped()
    arm.resume()
    assert not arm.is_software_stopped()


@pytest.mark.parametrize("failure", ["position_timeout", "brake_send"])
def test_observed_disable_invalidates_old_brake_send_until_recovery(
    connected, failure, caplog
):
    arm, _, _, state, seen = connected
    arm.enable()
    state.enabled[61] = 0
    assert arm.get_enable_state().state == "partial"
    state.enabled[61] = 1
    assert arm.get_enable_state().state == "enabled"
    with pytest.raises(StateError, match="J1.*brake release"):
        arm.set_angles([0.1] * 7)

    seen.clear()
    if failure == "position_timeout":
        state.missing_position.add(61)
        arm.enable()
        assert "brake release deferred; holding position unavailable" in caplog.text
        state.missing_position.clear()
    else:
        state.fail = (61, b"\xf4\x01")
        with pytest.raises(CANError):
            arm.enable()
        state.fail = None
    assert not any(payload[:1] in (b"\x2a", b"\xf4") for _, payload in seen)
    assert arm.get_enable_state().state == "enabled"
    with pytest.raises(StateError, match="J1.*brake release"):
        arm.move_j([0.1] * 7)

    seen.clear()
    arm.enable()
    assert [(mid, payload) for mid, payload in seen if payload[:1] == b"\xf4"] == [
        (61, b"\xf4\x01")
    ]
    arm.set_angles([0.1] * 7)
    arm._can_dispatcher._last_target_receipt.result(timeout=1)


def test_recovery_does_not_release_brake_if_drive_drops_enable_during_hold(
    connected, caplog
):
    arm, _, _, state, seen = connected
    state.drop_enabled_reply_for = {61}
    arm.enable()
    state.drop_enabled_reply_for.clear()
    state.drop_drive_on_hold.add(61)
    seen.clear()

    arm.enable()

    assert (61, b"\x0a" + bytes(4)) in seen
    assert not any(payload[:1] in (b"\x2a", b"\xf4") for _, payload in seen)
    assert "motor 61 has no confirmed enable feedback" in caplog.text
    assert arm.get_enable_state().state == "partial"


def test_timed_out_unstarted_lifecycle_frame_expires_before_dispatch():
    bus = QueuedDispatcher()
    try:
        with pytest.raises(TimeoutError):
            bus._send_checked(
                can.Message(arbitration_id=61, data=b"\x2a\x01"), timeout_s=0.01
            )
        bus._tx.drain()
        assert bus.sent == []
        assert bus._tx.get_health().expired == 1
    finally:
        bus._tx.close()


def test_failed_brake_delivery_preserves_enable_on_that_joint(connected):
    arm, _, _, state, seen = connected
    arm.enable()
    seen.clear()
    state.fail = (61, b"\xf4\x00")
    with pytest.raises(CANError):
        arm.disable()
    assert (61, b"\x2a\x00") not in seen
    assert arm._motors[0].enabled
    assert all(not m.enabled for m in arm._motors[1:])
