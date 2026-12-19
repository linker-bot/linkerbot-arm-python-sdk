"""Concurrent queries use one worker without losing fast or delayed replies."""

import struct
import threading
import time

import can
import pytest

from linkerbot_arm.arm.a7.motor import A7Motor, SensorType
from linkerbot_arm.arm.a7_lite.motor import A7liteMotor
from linkerbot_arm.arm.common.model import AngleState
from linkerbot_arm.arm.h75.motor import H75Motor
from linkerbot_arm.arm.h75.motor import SensorType as H75SensorType
from linkerbot_arm.arm.p7.motor_v2 import MotorV2
from linkerbot_arm.exceptions import ValidationError
from linkerbot_arm.periodic import PeriodicTask, scheduler_for
from linkerbot_arm.relay import DataRelay


class ReplyDispatcher:
    def __init__(self):
        self.callbacks = []
        self.sent = []
        self.quiet_ids = set()

    def subscribe(self, callback):
        self.callbacks.append(callback)

    def send(self, message):
        self.sent.append(message)
        if message.arbitration_id in self.quiet_ids or len(message.data) != 1:
            return
        # Deliver synchronously to expose the old send-before-wait race.
        reply = can.Message(
            arbitration_id=message.arbitration_id,
            is_extended_id=False,
            data=message.data + struct.pack("<f", 0.25),
        )
        for callback in self.callbacks:
            callback(reply)


def wait_for(predicate, timeout=1):
    deadline = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(0.001)


def test_overdue_position_and_read_tasks_keep_slot_order_across_owners(monkeypatch):
    monkeypatch.setattr(time, "monotonic", lambda: 10.0058)
    scheduler = scheduler_for(ReplyDispatcher())
    position = PeriodicTask(0.002, lambda *_: None, next_due=10.0015, clocked=True)
    read = PeriodicTask(0.002, lambda *_: None, next_due=10.001, clocked=True)
    next_read = PeriodicTask(0.002, lambda *_: None, next_due=10.0059, clocked=True)
    scheduler._tasks = {"position": [position], "read": [next_read, read]}
    assert [task for _, _, batch in scheduler._ordered_batches() for task in batch] == [
        read,
        position,
        next_read,
    ]


def test_clocked_slot_does_not_accumulate_rounding_across_a_long_pause():
    scheduler = scheduler_for(ReplyDispatcher())
    origin = 474000.000142857
    task = PeriodicTask(0.002, lambda *_: None, next_due=origin, clocked=True)
    for count in (0, 1, 179_999, 180_000):
        now = origin + count * task.interval_s
        due, task.next_due = scheduler._clocked_due(task, now)
        assert due == now and task.next_due > now


def test_v1_register_polling_spreads_measurements_without_reducing_rate(monkeypatch):
    from linkerbot_arm.arm.a7 import motor as v1

    scheduled = {}

    class CaptureScheduler:
        def replace(self, owner, tasks):
            scheduled[owner._id] = tasks

    monkeypatch.setattr(v1, "scheduler_for", lambda _: CaptureScheduler())
    monkeypatch.setattr(v1.time, "monotonic", lambda: 10.0)
    dispatcher = ReplyDispatcher()
    intervals = {
        SensorType.POSITION: 0.005,
        SensorType.VELOCITY: 0.005,
        SensorType.TORQUE: 0.005,
        SensorType.TEMPERATURE: 1.0,
    }
    for mid in range(61, 68):
        A7Motor(mid, dispatcher).start_polling(intervals)

    starts = sorted(task.next_due for tasks in scheduled.values() for task in tasks[:3])
    assert len(starts) == 21
    assert starts[0] == pytest.approx(10.0)
    assert starts[-1] < 10.005
    assert [b - a for a, b in zip(starts, starts[1:])] == pytest.approx(
        [0.005 / 21.0] * 20
    )
    for tasks in scheduled.values():
        assert [task.interval_s for task in tasks] == list(intervals.values())
        assert tasks[3].next_due == 0.0


@pytest.mark.parametrize("model", ["a7", "p7"])
def test_one_worker_for_all_queries_and_heartbeats_with_a_silent_joint(model):
    dispatcher = ReplyDispatcher()
    motors = [A7Motor(i, dispatcher) for i in range(7 if model == "a7" else 5)]
    if model == "p7":
        motors += [MotorV2(i, dispatcher) for i in (5, 6)]
        for motor in motors[5:]:
            motor._control_angle = AngleState(angle=0.1, timestamp=0)
    dispatcher.quiet_ids.add(0)
    intervals = {sensor: 0.01 for sensor in SensorType}
    try:
        for motor in motors:
            motor.start_polling(intervals)
        scheduler = scheduler_for(dispatcher)
        worker = scheduler._thread
        wait_for(lambda: hasattr(motors[1], "_temperature"))
        assert worker.is_alive()
        assert len(scheduler._tasks) == 7
        assert all(
            not motor._poll_threads for motor in motors if isinstance(motor, A7Motor)
        )
        assert all(
            motor._heartbeat_thread is None
            for motor in motors
            if isinstance(motor, MotorV2)
        )
        before = len(dispatcher.sent)
        wait_for(lambda: len(dispatcher.sent) >= before + 20)
        assert motors[1].angle.angle == 0.25
        assert not hasattr(motors[0], "_angle")
        if model == "p7":
            assert {m.arbitration_id for m in dispatcher.sent if len(m.data) == 8} == {
                5,
                6,
            }
        # Reconfiguration replaces jobs instead of adding duplicate polling.
        for motor in motors:
            motor.start_polling({SensorType.POSITION: 0.02})
        assert scheduler._thread is worker
        assert sum(map(len, scheduler._tasks.values())) == 7
    finally:
        for motor in motors:
            motor.stop_polling()
    assert not worker.is_alive()
    assert all(
        not relay._waiters
        for motor in motors
        if isinstance(motor, A7Motor)
        for relay in motor._read_relays.values()
    )
    motors[1].start_polling({SensorType.POSITION: 0.01})
    try:
        assert scheduler._thread is not worker and scheduler._thread.is_alive()
    finally:
        scheduler.close()


def test_lite_reporting_does_not_create_a_query_scheduler():
    dispatcher = ReplyDispatcher()
    motors = [A7liteMotor(i, dispatcher) for i in range(7)]
    assert len(motors) == 7
    assert not hasattr(dispatcher, "_arm_periodic_scheduler")
    assert dispatcher.sent == []


def test_all_query_reads_capture_synchronous_responses():
    motor = A7Motor(1, ReplyDispatcher())
    assert motor._read_register_float(SensorType.POSITION, timeout_s=0) == 0.25


def test_nonblocking_relay_ownership_cancel_and_send_failure():
    relay = DataRelay()
    notified = threading.Event()
    pending = relay.try_request(lambda: None, notified.set)
    assert (
        relay.try_request(lambda: pytest.fail("busy relay sent twice"), notified.set)
        is None
    )
    relay.push(b"response")
    assert notified.is_set() and pending.done and pending.result() == b"response"
    pending.cancel()  # idempotent after result()
    pending = relay.try_request(lambda: None, notified.set)
    pending.cancel()
    assert not relay._waiters and not relay._notifications
    assert relay.request(lambda: relay.push(b"sync"), 0) == b"sync"

    def failed_send():
        raise RuntimeError("send failed")

    with pytest.raises(RuntimeError):
        relay.try_request(failed_send, notified.set)
    assert not relay._waiters and not relay._request_lock.locked()


def test_periodic_reservation_does_not_block_a_synchronous_reader():
    relay = DataRelay()
    started, release = threading.Event(), threading.Event()
    received = []

    def request():
        received.append(relay.request(started.set, 1))
        release.set()

    thread = threading.Thread(target=request)
    thread.start()
    assert started.wait(1)
    assert (
        relay.try_request(lambda: pytest.fail("overlapping read"), lambda: None) is None
    )
    relay.push(42)
    assert release.wait(1)
    thread.join(1)
    assert received == [42]


@pytest.mark.parametrize("interval", [0, -1, True, float("nan"), float("inf")])
def test_invalid_intervals_are_rejected_before_starting_threads(interval):
    with pytest.raises(ValidationError):
        PeriodicTask(interval, lambda notify: None)


def test_timeout_cadence_remains_timeout_plus_configured_interval():
    dispatcher = ReplyDispatcher()
    dispatcher.quiet_ids.add(1)
    motor = A7Motor(1, dispatcher)
    motor.start_polling({SensorType.POSITION: 0.1})
    try:
        wait_for(lambda: len(dispatcher.sent) == 1)
        time.sleep(0.13)
        assert len(dispatcher.sent) == 1
        wait_for(lambda: len(dispatcher.sent) == 2)
    finally:
        motor.stop_polling()


def test_periodic_clock_retains_phase_and_skips_missed_ticks(monkeypatch):
    from linkerbot_arm import periodic

    clock = [10.0]
    monkeypatch.setattr(periodic.time, "monotonic", lambda: clock[0])
    scheduler = periodic.PeriodicScheduler()
    starts, deadlines = [], []
    task = PeriodicTask(0.01, lambda notify: starts.append(clock[0]))
    scheduler._tasks["owner"] = [task]
    wake_times = iter((10.013, 10.024, 10.067))

    class ClockEvent:
        def clear(self):
            pass

        def wait(self, timeout):
            deadlines.append(task.next_due)
            assert timeout > 0  # No catch-up spin or zero-timeout burst.
            try:
                clock[0] = next(wake_times)
            except StopIteration:
                scheduler._tasks.clear()

    scheduler._ready = ClockEvent()
    scheduler._run()
    assert starts == pytest.approx([10.0, 10.013, 10.024, 10.067])
    assert deadlines == pytest.approx([10.01, 10.02, 10.03, 10.07])


def test_receiving_replies_does_not_wait_for_the_scheduler_task_lock():
    """A busy query sweep must not hold up the next CAN frame on the RX worker."""
    from linkerbot_arm.periodic import PeriodicScheduler

    scheduler = PeriodicScheduler()
    entered, release, received = (threading.Event() for _ in range(3))
    relay = DataRelay()
    pending = relay.try_request(lambda: None, scheduler.wake)

    def busy_begin(notify):
        entered.set()
        assert release.wait(2)

    scheduler.replace("owner", [PeriodicTask(1.0, busy_begin)])
    receiver = threading.Thread(target=lambda: (relay.push(b"first"), received.set()))
    try:
        assert entered.wait(1)
        receiver.start()
        assert received.wait(0.3), "RX notification waited for the query sweep"
        assert pending.result() == b"first"
    finally:
        release.set()
        receiver.join(1)
        pending.cancel()
        scheduler.close()


def test_each_task_checks_the_clock_after_the_previous_task_finishes(monkeypatch):
    from linkerbot_arm import periodic

    clock = [10.0]
    monkeypatch.setattr(periodic.time, "monotonic", lambda: clock[0])
    scheduler = periodic.PeriodicScheduler()
    started = []

    def first(notify):
        clock[0] += 0.004

    second = PeriodicTask(0.01, lambda notify: started.append(clock[0]))
    second.next_due = 10.002
    scheduler._tasks["owner"] = [PeriodicTask(0.01, first), second]

    class OneSweep:
        def clear(self):
            pass

        def wait(self, timeout):
            assert timeout > 0  # No extra spin to discover the expired deadline.
            scheduler._tasks.clear()

    scheduler._ready = OneSweep()
    scheduler._run()
    assert started == pytest.approx([10.004])


def test_h75_queued_queries_keep_ownership_until_physical_send():
    """A delayed FIFO must not expire/re-enqueue unsent H75 register reads."""
    from linkerbot_transport import SendReceipt

    class QueuedDispatcher(ReplyDispatcher):
        def __init__(self):
            super().__init__()
            self.receipts = []

        def _submit_target_frames(self, frames):
            self.sent.extend(frames)
            receipt = SendReceipt()
            self.receipts.append(receipt)
            return receipt

    dispatcher = QueuedDispatcher()
    dispatcher.quiet_ids.add(61)
    motor = H75Motor(61, dispatcher)
    try:
        motor.start_polling({H75SensorType.POSITION: 0.01})
        wait_for(lambda: dispatcher.sent)
        time.sleep(0.07)  # Several intervals pass while the first send is queued.
        assert len(dispatcher.sent) == 1
        assert motor._get_relay(6)._request_lock.locked()
        assert len(dispatcher.receipts) == 1
        dispatcher.receipts[0].set_exception(RuntimeError("send failed"))
        wait_for(lambda: len(dispatcher.sent) == 2)
    finally:
        motor.stop_polling()
    assert not motor._get_relay(6)._request_lock.locked()


def test_close_seals_scheduler_and_releases_pending_relay():
    dispatcher = ReplyDispatcher()
    dispatcher.quiet_ids.add(1)
    motor = A7Motor(1, dispatcher)
    motor.start_polling({SensorType.POSITION: 1.0})
    wait_for(lambda: len(dispatcher.sent) == 1)
    scheduler = scheduler_for(dispatcher)
    scheduler.close()
    relay = motor._get_relay(int(SensorType.POSITION))
    assert not relay._request_lock.locked() and not relay._waiters
    with pytest.raises(RuntimeError, match="closed"):
        motor.start_polling({SensorType.POSITION: 1.0})


def test_concurrent_restart_and_stop_leave_no_duplicate_or_leaked_workers():
    dispatcher = ReplyDispatcher()
    motor = A7Motor(1, dispatcher)
    barrier = threading.Barrier(3)
    failures = []

    def cycle():
        try:
            barrier.wait(1)
            for _ in range(20):
                motor.start_polling({SensorType.POSITION: 0.01})
                motor.stop_polling()
        except BaseException as error:
            failures.append(error)

    threads = [threading.Thread(target=cycle) for _ in range(2)]
    for thread in threads:
        thread.start()
    barrier.wait(1)
    for thread in threads:
        thread.join(3)
        assert not thread.is_alive()
    scheduler_for(dispatcher).close()
    assert failures == []


@pytest.mark.parametrize("interval", [0.0025, 1 / 300])
@pytest.mark.parametrize("asynchronous", [False, True])
def test_one_missing_reply_does_not_add_a_full_period_of_backoff(
    monkeypatch, interval, asynchronous
):
    """After a healthy reply, one loss must not skip the next regular query."""
    from linkerbot_arm import periodic

    clock = [10.0]
    from types import SimpleNamespace

    monkeypatch.setattr(periodic, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    scheduler = periodic.PeriodicScheduler()
    relay = DataRelay()
    starts, received, replies = [], [], []

    def begin(notify):
        starts.append(clock[0])

        # Exactly one missing reply on an otherwise healthy connection.
        def send():
            if len(starts) != 2:
                if asynchronous:
                    replies.append(clock[0])
                else:
                    relay.push(clock[0])

        return relay.try_request(send, notify)

    task = PeriodicTask(interval, begin, received.append)
    scheduler._tasks["owner"] = [task]

    class ClockEvent:
        def set(self):
            pass

        def clear(self):
            pass

        def wait(self, timeout):
            assert timeout > 0, "retries must never spin or form a catch-up burst"
            assert clock[0] < 10.5, "scheduler stopped making progress"
            if replies:
                clock[0] += min(timeout, interval / 10)
                relay.push(replies.pop())
            else:
                clock[0] += timeout
            if len(received) >= 3:
                scheduler._tasks.clear()

    scheduler._ready = ClockEvent()
    scheduler._run()
    assert starts[:4] == pytest.approx([10 + i * interval for i in range(4)])
    assert max(b - a for a, b in zip(received, received[1:])) == pytest.approx(
        2 * interval
    )
    assert not relay._request_lock.locked()


def test_retry_credit_is_bounded_when_a_healthy_device_falls_silent(monkeypatch):
    """A single healthy response must not turn sustained silence into a retry storm."""
    from linkerbot_arm import periodic

    clock = [10.0]
    from types import SimpleNamespace

    monkeypatch.setattr(periodic, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    scheduler = periodic.PeriodicScheduler()
    relay = DataRelay()
    starts = []

    def begin(notify):
        starts.append(clock[0])
        return relay.try_request(
            lambda: relay.push(b"healthy") if len(starts) == 1 else None, notify
        )

    task = PeriodicTask(0.01, begin, lambda value: None)
    scheduler._tasks["owner"] = [task]

    class ClockEvent:
        def set(self):
            pass

        def clear(self):
            pass

        def wait(self, timeout):
            assert timeout > 0
            assert clock[0] < 10.5, "scheduler stopped making progress"
            clock[0] += timeout
            if len(starts) >= 5:
                scheduler._remove("owner")

    scheduler._ready = ClockEvent()
    scheduler._run()
    # One retry on the regular clock, then the original timeout + interval.
    assert starts == pytest.approx([10.0, 10.01, 10.02, 10.04, 10.06])
    assert not relay._request_lock.locked()


@pytest.mark.parametrize("send_failure", [False, True])
def test_retry_credit_does_not_bypass_queued_sends_or_send_errors(
    monkeypatch, send_failure
):
    from types import SimpleNamespace

    from linkerbot_transport import SendOutcome, SendReceipt, SendResult

    from linkerbot_arm import periodic

    clock = [10.0]
    monkeypatch.setattr(periodic, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    scheduler = periodic.PeriodicScheduler()
    relay = DataRelay()
    receipt = SendReceipt(monotonic=lambda: clock[0])
    starts = []

    def begin(notify):
        starts.append(clock[0])

        def send():
            if len(starts) == 1:
                relay.push(b"healthy")
            elif len(starts) == 2:
                if send_failure:
                    raise RuntimeError("test send failed")
                return receipt

        return relay.try_request(send, notify)

    scheduler._tasks["owner"] = [PeriodicTask(0.01, begin, lambda value: None)]

    class ClockEvent:
        def __init__(self):
            self.set_count = 0

        def set(self):
            self.set_count += 1

        def clear(self):
            pass

        def wait(self, timeout):
            assert timeout > 0
            if (send_failure and len(starts) == 4) or (
                not send_failure and len(starts) == 3
            ):
                scheduler._remove("owner")
                return
            if not send_failure and not receipt.done() and clock[0] >= 10.01999:
                # Advance to the actual FIFO send completion, between scheduler
                # ticks. The queued request must no longer arm periodic probes.
                assert timeout == pytest.approx(1.0)
                assert relay._request_lock.locked()
                clock[0] = 10.027
                notifications = self.set_count
                receipt.set_result(
                    SendResult(SendOutcome.DISPATCHED, 0, 10.01, clock[0], clock[0])
                )
                assert self.set_count == notifications + 1
            else:
                clock[0] += timeout

    scheduler._ready = ClockEvent()
    scheduler._run()
    expected = [10.0, 10.01, 10.02, 10.04] if send_failure else [10.0, 10.01, 10.037]
    assert starts == pytest.approx(expected)
    assert not relay._request_lock.locked()


def test_late_tick_rounding_cannot_schedule_the_same_cycle_twice(monkeypatch):
    """Float division can round a two-period delay to 1.9999999999999."""
    from types import SimpleNamespace

    from linkerbot_arm import periodic

    clock = [10.04]
    monkeypatch.setattr(periodic, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    scheduler = periodic.PeriodicScheduler()
    starts = []
    task = PeriodicTask(0.01, lambda notify: starts.append(clock[0]), next_due=10.02)
    scheduler._tasks["owner"] = [task]

    class ClockEvent:
        def clear(self):
            pass

        def wait(self, timeout):
            assert timeout == pytest.approx(0.01)
            assert task.next_due > clock[0]
            scheduler._tasks.clear()

    scheduler._ready = ClockEvent()
    scheduler._run()
    assert starts == [10.04]
    assert task.next_due == pytest.approx(10.05)
