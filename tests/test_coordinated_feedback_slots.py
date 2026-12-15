"""Verify slot timing and motion receipts without real CAN or sleep deadlines."""

from concurrent.futures import Future
from contextlib import contextmanager
from threading import Event, RLock, Thread
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from linkerbot_transport import SendOutcome, SendReceipt

from linkerbot_arm._transport import feedback_slots
from linkerbot_arm.exceptions import CANError, StateError, TimeoutError


@pytest.fixture
def slot_clock(monkeypatch):
    @contextmanager
    def start(layout="shared", interval=0.0025):
        clock = SimpleNamespace(now=100.0)
        scheduler = Mock()
        motors = [SimpleNamespace() for _ in range(7)]
        sent = []

        def send(target, deadline, _budget):
            assert clock.now < deadline
            receipt = SendReceipt.completed()
            target.motor._target_receipt = receipt
            sent.append((target.axis, clock.now))
            return receipt

        dispatcher = SimpleNamespace(
            _target_lock=RLock(),
            _max_target_age_s=None,
            _motion_paused=False,
            _send_scheduled_frame=Mock(side_effect=send),
            _cancel_scheduled_frames=Mock(),
        )
        monkeypatch.setattr(
            feedback_slots, "time", SimpleNamespace(monotonic=lambda: clock.now)
        )
        monkeypatch.setattr(feedback_slots, "scheduler_for", lambda _: scheduler)
        slots = feedback_slots.FeedbackSlots(
            dispatcher, interval, motors, layout=layout
        )
        slots.start()
        targets = tuple(
            SimpleNamespace(motor=motor, axis=axis) for axis, motor in enumerate(motors)
        )
        detected = Event()

        class WaitingFuture(Future):
            def result(self, timeout=None):
                detected.set()
                # Clock progress in this test is independent of wall time.
                return super().result(timeout=1)

        original = feedback_slots._PositionPlan
        monkeypatch.setattr(
            feedback_slots,
            "_PositionPlan",
            lambda *args: original(*args, admission=WaitingFuture()),
        )
        clock.now += 0.0001
        errors = []

        def submit():
            try:
                slots.submit(targets)
            except Exception as error:
                errors.append(error)

        worker = Thread(target=submit)
        worker.start()
        try:
            assert detected.wait(1)
            tasks = scheduler.replace.call_args.args[1]
            yield slots, clock, dispatcher, motors, sent, tasks, worker, errors
        finally:
            slots.close()
            worker.join(1)
            assert not worker.is_alive()

    return start


def tick(clock, tasks, at):
    clock.now = at
    for task in tasks:
        task.begin(None)


def test_position_replaces_only_its_own_axis_slot(slot_clock):
    with slot_clock() as (
        slots,
        clock,
        dispatcher,
        motors,
        sent,
        tasks,
        worker,
        errors,
    ):
        first = slots.epoch + slots.interval_s
        tick(clock, tasks, first - 0.00001)
        assert not sent
        for axis, motor in enumerate(motors):
            due = slots.phase_for(motor) + slots.interval_s
            tick(clock, tasks, due)
            assert sent[-1] == (axis, due)
            assert len(sent) == axis + 1
            assert slots.covers_query(motor)
            assert slots.scheduled(motor)
            assert all(not slots.covers_query(later) for later in motors[axis + 1 :])
        worker.join(1)
        assert not errors
        for index in range(1, 4):
            for motor in motors:
                tick(
                    clock,
                    tasks,
                    slots.phase_for(motor) + (index + 1) * slots.interval_s,
                )
                assert not slots.covers_query(motor)
        assert len(sent) == 7
        receipt = dispatcher._last_target_receipt
        assert receipt.outcome is SendOutcome.DISPATCHED
        assert receipt.sent_frames == receipt.frame_count == 7


@pytest.mark.parametrize("layout", ["p7", "separate"])
def test_500_hz_p7_and_h75_match_script_phases(slot_clock, layout):
    with slot_clock(layout, 0.002) as (
        slots,
        clock,
        _,
        motors,
        sent,
        tasks,
        worker,
        errors,
    ):
        order = (5, 0, 1, 2, 6, 3, 4) if layout == "p7" else range(7)
        first = slots.epoch + (0.002 if layout == "p7" else 0.0)
        due = {
            axis: first
            + (
                (rank % 5 + rank / 7) * 0.002
                if layout == "p7"
                else (rank * 5 + 0.5) * 0.002 / 7
            )
            for rank, axis in enumerate(order)
        }
        for axis, at in sorted(due.items(), key=lambda item: item[1]):
            tick(clock, tasks, at + 1e-9)
            assert sent[-1][0] == axis
            assert slots.covers_query(motors[axis]) is (layout == "p7")
            if layout == "separate":
                assert not any(slots.covers_query(motor) for motor in motors)
        worker.join(1)
        assert not errors
        assert [axis for axis, _ in sent] == sorted(due, key=due.get)


@pytest.mark.parametrize("reason", ["stop", "missed", "send_failure"])
def test_abort_keeps_sent_prefix_and_drops_unsent_suffix(slot_clock, reason):
    with slot_clock() as (
        slots,
        clock,
        dispatcher,
        motors,
        sent,
        tasks,
        worker,
        errors,
    ):
        first = slots.epoch + slots.interval_s
        tick(clock, tasks, first)
        if reason == "stop":
            slots.cancel_pending(cancel_queued=True)
        elif reason == "send_failure":
            dispatcher._send_scheduled_frame.side_effect = CANError("injected TX fault")
            tick(clock, tasks, slots.phase_for(motors[1]) + slots.interval_s)
        tick(clock, tasks, first + 0.05)
        worker.join(1)
        assert len(errors) == 1
        expected = {
            "stop": StateError,
            "missed": TimeoutError,
            "send_failure": CANError,
        }
        assert isinstance(errors[0], expected[reason])
        assert sent == [(0, first)]
        receipt = dispatcher._last_target_receipt
        assert receipt.outcome is SendOutcome.FAILED
        assert receipt.sent_frames == 1
        assert receipt.frame_count == 7
        dispatcher._cancel_scheduled_frames.assert_called_once()
