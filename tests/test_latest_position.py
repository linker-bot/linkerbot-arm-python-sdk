"""Public streaming targets use the same replacement rule at every feedback rate."""

import struct
import threading
import time
import uuid
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from linkerbot_transport import SendOutcome

from linkerbot_arm import A7, H75, P7, A7lite, ControlMode
from linkerbot_arm._transport import feedback_slots
from linkerbot_arm._transport.can import ManagedCANDispatcher
from linkerbot_arm._transport.targets import start_feedback_slots
from linkerbot_arm.comm.can import CANMessageDispatcher
from tests.arm.h75.test_h75 import arm as arm
from tests.test_motion_batches import QueuedDispatcher, make_arm


@pytest.mark.parametrize("model", [A7, A7lite, H75, P7])
@pytest.mark.parametrize("feedback_hz", [0, 50, 400])
def test_only_latest_unstarted_group_is_sent(model, feedback_hz, arm, monkeypatch):
    dispatcher = QueuedDispatcher()
    if model is H75:
        arm.enable()  # Complete the lifecycle on the synchronous fake first.
    else:
        arm = make_arm(model, dispatcher)
    arm._can_dispatcher = dispatcher
    arm._control_mode = ControlMode.PP
    for motor in arm._motors:
        motor._dispatcher = dispatcher
        motor._enabled = True
    slots = None
    try:
        scheduler = Mock()
        clock = SimpleNamespace(now=time.monotonic() + 2)
        monkeypatch.setattr(feedback_slots, "scheduler_for", lambda _: scheduler)
        monkeypatch.setattr(
            feedback_slots, "time", SimpleNamespace(monotonic=lambda: clock.now)
        )
        separate = model is H75 and feedback_hz == 400
        if feedback_hz:
            slots = start_feedback_slots(
                dispatcher,
                1 / feedback_hz,
                arm._motors,
                layout="separate" if separate else "shared",
            )
        receipts = []
        for angle in (0.1, 0.2, 0.3):
            arm.set_angles([angle] * 7)
            receipts.append(dispatcher._last_target_receipt)
        assert [r.outcome for r in receipts[:2]] == [SendOutcome.SUPERSEDED] * 2
        if feedback_hz == 400:
            tasks = (
                scheduler.replace.call_args.args[1]
                if separate
                else [slots.query_task(motor, None) for motor in arm._motors]
            )
            for due, task in sorted(
                (task.next_due + i * slots.interval_s, task)
                for task in tasks
                for i in range(4)
            ):
                clock.now = due + 1e-9
                task.begin(None, due)
                dispatcher._tx.drain()
        else:
            assert arm.get_motion_health().queue.pending_latest == 1
        dispatcher._tx.drain()
        health = arm.get_motion_health()
        assert health.last_outcome is SendOutcome.DISPATCHED
        assert health.last_frame_count == health.last_sent_frames == 7
        expected = [m._prepare_angle(0.3).message for m in arm._motors]
        assert [m.arbitration_id for m in dispatcher.sent] == [
            m.arbitration_id for m in expected
        ]
        assert [bytes(m.data) for m in dispatcher.sent] == [
            bytes(m.data) for m in expected
        ]
    finally:
        if slots is not None:
            slots.close()
        dispatcher._tx.close()


@pytest.mark.parametrize("backend", ["dispatcher", "cantransport"])
def test_started_batch_finishes_before_latest_successor(monkeypatch, backend):
    name = f"arm-latest-{uuid.uuid4().hex}"
    dispatcher = (
        CANMessageDispatcher(name, "virtual")
        if backend == "dispatcher"
        else ManagedCANDispatcher(name, "virtual", "a7", "right")
    )
    arm = make_arm(A7, dispatcher)
    for motor in arm._motors:
        motor._enabled = True
    send_name = "_dispatch_frame" if backend == "dispatcher" else "_dispatch"
    original = getattr(dispatcher, send_name)
    sent = []
    entered, release = threading.Event(), threading.Event()

    def block_second_axis(frame):
        if len(sent) == 1:
            entered.set()
            assert release.wait(1)
        result = original(frame)
        sent.append(bytes(frame.data))
        return result

    monkeypatch.setattr(dispatcher, send_name, block_second_axis)
    try:
        arm.set_angles([0.1] * 7)
        first = dispatcher._last_target_receipt
        assert entered.wait(1)
        arm.set_angles([0.2] * 7)
        middle = dispatcher._last_target_receipt
        arm.set_angles([0.3] * 7)
        last = dispatcher._last_target_receipt
        assert middle.outcome is SendOutcome.SUPERSEDED
        release.set()
        assert first.result(timeout=1).outcome is SendOutcome.DISPATCHED
        assert last.result(timeout=1).outcome is SendOutcome.DISPATCHED
        assert sent == [
            b"\x0a" + struct.pack("<f", x) for x in (0.1, 0.3) for _ in range(7)
        ]
    finally:
        release.set()
        dispatcher.stop()


def test_planned_move_cannot_be_followed_by_older_stream_target():
    dispatcher = QueuedDispatcher()
    arm = make_arm(A7, dispatcher)
    for motor in arm._motors:
        motor._enabled = True
    try:
        arm.set_angles([0.5] * 7)
        previous = dispatcher._last_target_receipt
        arm.move_j([0.1] * 7, blocking=False)
        dispatcher._tx.drain()
        assert previous.outcome is SendOutcome.FAILED
        assert [bytes(m.data) for m in dispatcher.sent] == [
            b"\x0a" + struct.pack("<f", 0.1)
        ] * 7
    finally:
        arm._motion_timer.cancel()
        dispatcher._tx.close()


def test_position_group_reports_confirmed_prefix_on_send_failure(monkeypatch):
    dispatcher = QueuedDispatcher()
    arm = make_arm(A7, dispatcher)
    for motor in arm._motors:
        motor._enabled = True
    original = dispatcher.dispatch

    def fail_third_axis(frame):
        if len(dispatcher.sent) == 2:
            raise OSError("simulated axis failure")
        return original(frame)

    monkeypatch.setattr(dispatcher, "dispatch", fail_third_axis)
    try:
        arm.set_angles([0.1] * 7)
        dispatcher._tx.drain()
        health = arm.get_motion_health()
        assert health.last_outcome is SendOutcome.FAILED
        assert health.last_sent_frames == 2 and health.last_frame_count == 7
        assert "simulated axis failure" in health.last_error
    finally:
        dispatcher._tx.close()


def test_age_budget_discards_stale_stream_target_without_replay(monkeypatch):
    clock = SimpleNamespace(now=10.0)
    monkeypatch.setattr(
        "linkerbot_arm._transport.targets.time",
        SimpleNamespace(monotonic=lambda: clock.now),
    )
    dispatcher = QueuedDispatcher(clock=lambda: clock.now)
    arm = make_arm(A7, dispatcher)
    for motor in arm._motors:
        motor._enabled = True
    try:
        arm.set_motion_queue_policy(max_target_age_s=0.02)
        arm.set_angles([0.1] * 7)
        clock.now += 0.03
        dispatcher._tx.drain()
        health = arm.get_motion_health()
        assert health.queue.expired == 1 and health.last_sent_frames == 0
        assert dispatcher.sent == []
        arm.set_angles([0.2] * 7)
        dispatcher._tx.drain()
        assert [bytes(m.data) for m in dispatcher.sent] == [
            b"\x0a" + struct.pack("<f", 0.2)
        ] * 7
    finally:
        dispatcher._tx.close()
