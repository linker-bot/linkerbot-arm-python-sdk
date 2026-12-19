"""Verify protocol-script cadence, bounded admission and late-slot handling."""

from threading import RLock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from linkerbot_transport import SendOutcome, SendReceipt

from linkerbot_arm._transport import feedback_slots
from linkerbot_arm.exceptions import CANError, StateError, TimeoutError


@pytest.fixture
def slot_clock(monkeypatch):
    def start(layout="shared", interval=0.0025):
        clock = SimpleNamespace(now=100.0)
        scheduler = Mock()
        motors = [SimpleNamespace() for _ in range(7)]
        sent = []

        def send(target, deadline, _budget):
            assert clock.now < deadline
            receipt = SendReceipt.completed()
            target.motor._target_receipt = receipt
            sent.append(("position", target.axis, target.value, clock.now))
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

        def query(axis):
            return lambda _notify, _deadline: sent.append(
                ("read", axis, None, clock.now)
            )

        tasks = [
            slots.query_task(motor, query(axis)) for axis, motor in enumerate(motors)
        ]
        if layout == "separate":
            tasks += scheduler.replace.call_args.args[1]

        def submit(value=0):
            slots.submit(
                tuple(
                    SimpleNamespace(motor=motor, axis=axis, value=value)
                    for axis, motor in enumerate(motors)
                )
            )
            return dispatcher._last_target_receipt

        return slots, clock, dispatcher, sent, tasks, submit

    return start


def tick(clock, task, due):
    clock.now = due + 1e-9
    return task.begin(None, due)


@pytest.mark.parametrize("interval, periods", [(0.0025, 4), (0.002, 5)])
def test_one_position_and_remaining_reads_per_control_window(
    slot_clock, interval, periods
):
    slots, clock, _, sent, tasks, submit = slot_clock(interval=interval)
    for value in range(10):
        clock.now = slots.epoch + value * 0.01 + 0.0001
        before = len(sent)
        receipt = submit(value)
        assert not receipt.done() and len(sent) == before
        for cycle in range(1, periods + 1):
            for axis, task in enumerate(tasks):
                tick(clock, task, task.next_due + (value * periods + cycle) * interval)
                assert sent[-1][:3] == (
                    ("position", axis, value) if cycle == 1 else ("read", axis, None)
                )
        assert len(sent) == (value + 1) * 7 * periods
        assert receipt.outcome is SendOutcome.DISPATCHED
        assert receipt.sent_frames == 7
    slots.close()


def test_h75_interleaves_positions_without_consuming_any_query_slots(slot_clock):
    slots, clock, _, sent, tasks, submit = slot_clock("separate", 0.002)
    spacing = 0.002 / 7
    clock.now += 0.00195
    # First full feedback round follows the first application target.
    first = slots.epoch + 0.002
    receipt = submit()
    for due, task in sorted(
        (task.next_due + cycle * 0.002, task) for task in tasks for cycle in range(1, 6)
    ):
        tick(clock, task, due)
    positions = [(axis, at) for kind, axis, _, at in sent if kind == "position"]
    assert [axis for axis, _ in positions] == list(range(7))
    assert [at for _, at in positions] == pytest.approx(
        [first + (axis * 5 + 0.5) * spacing for axis in range(7)], abs=1e-8, rel=0
    )
    assert sum(frame[0] == "read" for frame in sent) == 35
    assert receipt.sent_frames == 7
    # A faster control cadence uses fewer feedback rounds for positioning.
    clock.now = slots.epoch + 0.014
    slot_group = submit()
    clock.now += 1 / 150
    slot_group2 = submit()
    assert slot_group.outcome is SendOutcome.SUPERSEDED
    group_times = [due for due, _ in slots._pending.slots.values()]
    assert group_times[-1] - group_times[0] == pytest.approx(20 * spacing)
    assert not slot_group2.done()
    slots.close()


def test_h75_accepts_non_integer_control_to_query_ratio(slot_clock):
    slots, clock, _, sent, tasks, submit = slot_clock("separate", 0.0025)
    targets = {}
    events = [
        (task.next_due + cycle * slots.interval_s, task, None)
        for task in tasks
        for cycle in range(84)
    ]
    events += [(slots.epoch + 0.001 + i / 150, None, i) for i in range(30)]
    for due, task, value in sorted(events, key=lambda event: event[0]):
        if task is not None:
            tick(clock, task, due)
        else:
            clock.now = due
            targets[value] = submit(value)
    assert sum(frame[0] == "read" for frame in sent) == 84 * 7
    assert all(receipt.sent_frames == 7 for receipt in targets.values())
    slots.close()


@pytest.mark.parametrize("reason", ["stop", "missed", "send_failure"])
def test_abort_keeps_sent_prefix_and_drops_unsent_suffix(slot_clock, reason):
    slots, clock, dispatcher, sent, tasks, submit = slot_clock()
    clock.now += 0.0001
    receipt = submit()
    tick(clock, tasks[0], tasks[0].next_due + slots.interval_s)
    if reason == "stop":
        slots.cancel_pending(cancel_queued=True)
    elif reason == "send_failure":
        dispatcher._send_scheduled_frame.side_effect = CANError("injected TX fault")
        tick(clock, tasks[1], tasks[1].next_due + slots.interval_s)
    tick(clock, tasks[0], tasks[0].next_due + 0.05)
    expected = {"stop": StateError, "missed": TimeoutError, "send_failure": CANError}
    assert isinstance(receipt.exception(timeout=0), expected[reason])
    assert [frame[:3] for frame in sent if frame[0] == "position"] == [
        ("position", 0, 0)
    ]
    assert receipt.outcome is SendOutcome.FAILED
    assert receipt.sent_frames == 1
    dispatcher._cancel_scheduled_frames.assert_called_once()
    slots.close()


def test_latest_waiting_target_keeps_started_group_coherent(slot_clock):
    slots, clock, _, sent, tasks, submit = slot_clock()
    clock.now += 0.0001
    first = submit(1)
    tick(clock, tasks[0], tasks[0].next_due + slots.interval_s)
    second = submit(2)
    latest = submit(3)
    assert second.outcome is SendOutcome.SUPERSEDED
    for axis in range(1, 7):
        tick(clock, tasks[axis], tasks[axis].next_due + slots.interval_s)
    for task in tasks:
        tick(clock, task, task.next_due + 2 * slots.interval_s)
    assert [frame[2] for frame in sent] == [1] * 7 + [3] * 7
    assert first.sent_frames == latest.sent_frames == 7
    slots.close()


def test_failed_group_does_not_drop_queued_successor(slot_clock):
    slots, clock, dispatcher, sent, tasks, submit = slot_clock()
    clock.now += 0.0001
    failed = submit(1)
    tick(clock, tasks[0], tasks[0].next_due + slots.interval_s)
    next_target = submit(2)
    send = dispatcher._send_scheduled_frame.side_effect
    dispatcher._send_scheduled_frame.side_effect = CANError("injected TX fault")
    tick(clock, tasks[1], tasks[1].next_due + slots.interval_s)
    assert sent[-1][:3] == ("read", 1, None)
    dispatcher._send_scheduled_frame.side_effect = send
    for task in tasks:
        tick(clock, task, task.next_due + 2 * slots.interval_s)
    assert [value for kind, _, value, _ in sent if kind == "position"] == [1] + [2] * 7
    assert failed.sent_frames == 1 and failed.outcome is SendOutcome.FAILED
    assert next_target.outcome is SendOutcome.DISPATCHED
    slots.close()


def test_pending_read_does_not_hold_position_slot(slot_clock):
    slots, clock, _, sent, tasks, submit = slot_clock()
    motor = slots._motors[0]
    pending = SendReceipt()
    read = Mock(return_value=pending)
    task = slots.query_task(motor, read)
    assert tick(clock, task, task.next_due) is pending
    clock.now += 0.0001
    submit(1)
    tick(clock, task, task.next_due + slots.interval_s)
    assert sent[-1][:3] == ("position", 0, 1)
    for other in tasks[1:]:
        tick(clock, other, other.next_due + slots.interval_s)
    tick(clock, task, task.next_due + 2 * slots.interval_s)
    assert read.call_count == 1  # a second read cannot pile up
    slots.close()
