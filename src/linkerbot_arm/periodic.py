"""One event-driven periodic scheduler per arm connection.

Query tasks retain nonblocking relay requests while other joints continue.
Reporting motors register no query tasks; heartbeat motors use the same clock.
"""

import logging
import math
import threading
import time
from collections.abc import Callable
from contextlib import nullcontext
from dataclasses import dataclass, field

from linkerbot_transport import SendOutcome, SendReceipt

from linkerbot_arm.exceptions import CANError, ValidationError

logger = logging.getLogger(__name__)
_creation_lock = threading.Lock()


@dataclass(frozen=True, slots=True)
class _RetryAfter:
    """Retry a skipped callback without waiting out a long nominal interval."""

    delay_s: float


@dataclass
class PeriodicTask:
    interval_s: float
    begin: Callable
    consume: Callable | None = None
    pending: object | None = None
    deadline: float = 0.0
    next_due: float = 0.0
    ready: Callable[[], bool] | None = None
    clocked: bool = False  # begin(notify, due) on a fixed phase grid
    _retry_on_timeout: bool = field(
        default=False, init=False, repr=False, compare=False
    )
    _send_receipt: SendReceipt | None = field(default=None, init=False, repr=False)
    _waiting_for_send: bool = field(default=False, init=False, repr=False)
    _phase_origin: float | None = field(default=None, init=False, repr=False)

    def __post_init__(self):
        if (
            isinstance(self.interval_s, bool)
            or not isinstance(self.interval_s, (float, int))
            or not math.isfinite(self.interval_s)
            or self.interval_s <= 0
        ):
            raise ValidationError("poll interval must be finite and positive")


class PeriodicScheduler:
    def __init__(self):
        self._condition = threading.Condition(threading.RLock())
        self._ready = threading.Event()
        self._tasks = {}
        self._thread = None
        self._lifecycle_lock = threading.RLock()
        self._closed = False

    def wake(self, _receipt=None):
        # RX notifications must not wait for a query/consume sweep to release
        # the task lock. Otherwise one reply can stall all following CAN frames.
        # Event also retains a notification delivered just before wait().
        self._ready.set()

    def replace(self, owner, tasks):
        with self._lifecycle_guard(), self._condition:
            if self._closed:
                raise RuntimeError("arm periodic scheduler is closed")
            self._remove(owner)
            if tasks:
                # A fresh registration identity also invalidates an active
                # sweep when a callback replaces its own task list.
                self._tasks[owner] = list(tasks)
            if self._tasks and (self._thread is None or not self._thread.is_alive()):
                self._thread = threading.Thread(
                    target=self._run, daemon=True, name="LinkerbotArm.periodic"
                )
                self._thread.start()
            self.wake()

    def _lifecycle_guard(self):
        # Callbacks already own the task lock. Waiting for a lifecycle caller
        # here would invert its lifecycle -> task lock order. Only external
        # callers need serialization across worker join/restart.
        if threading.current_thread() is self._thread:
            return nullcontext()
        return self._lifecycle_lock

    def _remove(self, owner):
        for task in self._tasks.pop(owner, ()):
            task._send_receipt = None
            task._waiting_for_send = False
            if task.pending is not None:
                task.pending.cancel()
                task.pending = None

    def remove(self, owner):
        # Serialize a last-owner stop with a new start, without holding the
        # condition while joining the worker that needs it in order to exit.
        with self._lifecycle_guard():
            with self._condition:
                self._remove(owner)
                self.wake()
                thread = self._thread if not self._tasks else None
            self._join(thread)

    def close(self):
        with self._lifecycle_guard():
            with self._condition:
                self._closed = True
                for owner in tuple(self._tasks):
                    self._remove(owner)
                self.wake()
                thread = self._thread
            self._join(thread)

    @staticmethod
    def _join(thread):
        if thread is not None and thread is not threading.current_thread():
            thread.join(2)
            if thread.is_alive():
                raise RuntimeError("arm periodic worker did not stop")

    @staticmethod
    def _clocked_due(task, now):
        if task._phase_origin is None:
            task._phase_origin = task.next_due or now
        origin, gap = task._phase_origin, task.interval_s
        elapsed = int((now - origin) / gap)
        due = origin + elapsed * gap
        if origin + (elapsed + 1) * gap <= now:
            elapsed += 1
            due = origin + elapsed * gap
        return due, origin + (elapsed + 1) * gap

    def _ordered_batches(self):
        """Yield overdue clocked slots in chronological order across owners."""
        now = time.monotonic()
        due, rest = [], []
        for owner, tasks in self._tasks.items():
            remaining = []
            for task in tasks:
                if task.clocked and task.next_due <= now:
                    tick, _ = self._clocked_due(task, now)
                    due.append((tick, owner, tasks, (task,)))
                else:
                    remaining.append(task)
            if remaining:
                rest.append((owner, tasks, remaining))
        if len(due) > 1:
            # H75 half-step writes must follow the preceding query when
            # the OS wakes us after both deadlines.
            due.sort(key=lambda slot: slot[0])
        for _, owner, tasks, selected in due:
            yield owner, tasks, selected
        yield from rest

    def _run(self):
        while True:
            # Clear before inspecting pending replies/tasks. Anything arriving
            # during the sweep remains set until the following wait.
            self._ready.clear()
            with self._condition:
                if not self._tasks:
                    self._thread = None
                    return
                nearest = time.monotonic() + 1.0
                for owner, tasks, selected in self._ordered_batches():
                    for task in selected:
                        if self._tasks.get(owner) is not tasks:
                            break
                        if task.ready is not None and not task.ready():
                            continue
                        now = time.monotonic()
                        try:
                            if task._send_receipt is not None and now >= task.next_due:
                                receipt = task._send_receipt
                                if not receipt.done():
                                    if not task._waiting_for_send:
                                        task._waiting_for_send = True
                                        receipt.add_done_callback(self.wake)
                                    continue
                                task._send_receipt = None
                                if task._waiting_for_send:
                                    # Resume the delayed poll once, then give
                                    # its successor a full period. Don't burst.
                                    task._waiting_for_send = False
                                    task.next_due = now
                            if task.pending is not None:
                                if task.pending.done:
                                    value = task.pending.result()
                                    task.pending = None
                                    if task.consume is not None:
                                        task.consume(value)
                                    if self._tasks.get(owner) is not tasks:
                                        break
                                    task._retry_on_timeout = True
                                    now = time.monotonic()
                                elif now >= task.deadline or task.deadline == math.inf:
                                    receipt = getattr(
                                        task.pending, "send_receipt", None
                                    )
                                    if isinstance(receipt, SendReceipt):
                                        if not receipt.done():
                                            # An accepted FIFO frame cannot be
                                            # retracted by cancelling its relay.
                                            # Once it outlives the initial budget,
                                            # wake on send completion instead of
                                            # polling the queue every interval.
                                            if task.deadline != math.inf:
                                                task.deadline = math.inf
                                                receipt.add_done_callback(self.wake)
                                            continue
                                        result = receipt.result(timeout=0)
                                        if result.outcome is not SendOutcome.DISPATCHED:
                                            raise CANError(
                                                "Periodic CAN query was not dispatched"
                                            )
                                        task.deadline = (
                                            result.completed_at_s + task.interval_s
                                        )
                                        if now < task.deadline:
                                            nearest = min(nearest, task.deadline)
                                            continue
                                    task.pending.cancel()
                                    task.pending = None
                                    # An isolated missing/late reply on a healthy
                                    # task must not add an idle cycle. Keep its
                                    # regular clock for one retry; renewed silence
                                    # retains the original timeout-plus-interval
                                    # backoff. Unsent FIFO work is never retried.
                                    if not task._retry_on_timeout:
                                        task.next_due = now + task.interval_s
                                    task._retry_on_timeout = False
                                else:
                                    nearest = min(nearest, task.deadline)
                                    continue
                            if now >= task.next_due:
                                # Retain the clock phase instead of accumulating
                                # one OS wake-up delay on every cycle. Skip late
                                # ticks rather than issuing catch-up bursts.
                                if task.clocked:
                                    due, task.next_due = self._clocked_due(task, now)
                                    pending = task.begin(self.wake, due)
                                elif task.next_due == 0.0:
                                    task.next_due = now + task.interval_s
                                    pending = task.begin(self.wake)
                                else:
                                    ticks = (
                                        int((now - task.next_due) / task.interval_s) + 1
                                    )
                                    task.next_due += ticks * task.interval_s
                                    # Division can round an exact multi-period
                                    # delay down (e.g. 1.9999999999999). Never
                                    # leave the next tick at/before this one.
                                    if task.next_due <= now:
                                        task.next_due += task.interval_s
                                    pending = task.begin(self.wake)
                                if self._tasks.get(owner) is not tasks:
                                    # begin() can synchronously stop/replace its
                                    # owner before returning a new relay request.
                                    # That request was not visible to _remove().
                                    if pending is not None and not isinstance(
                                        pending, (SendReceipt, _RetryAfter)
                                    ):
                                        pending.cancel()
                                    break
                                if isinstance(pending, _RetryAfter):
                                    task.next_due = time.monotonic() + min(
                                        task.interval_s, pending.delay_s
                                    )
                                    pending = None
                                elif isinstance(pending, SendReceipt):
                                    # Send-only work has no matched response.
                                    # Clocked slots bound pending reads themselves:
                                    # an outstanding read cannot suppress a position.
                                    if not task.clocked:
                                        task._send_receipt = pending
                                    pending = None
                                task.pending = pending
                                task.deadline = now + task.interval_s
                                if task.pending is not None and task.pending.done:
                                    value = task.pending.result()
                                    task.pending = None
                                    if task.consume is not None:
                                        task.consume(value)
                                    task._retry_on_timeout = True
                            nearest = min(nearest, task.next_due)
                        except Exception:
                            if task.pending is not None:
                                task.pending.cancel()
                                task.pending = None
                            task._retry_on_timeout = False
                            if not task.clocked:
                                task.next_due = time.monotonic() + task.interval_s
                            nearest = min(nearest, task.next_due)
                            logger.exception("Arm periodic task failed")
                timeout = max(0.0, nearest - time.monotonic())
            self._ready.wait(timeout)


def scheduler_for(dispatcher):
    with _creation_lock:
        scheduler = getattr(dispatcher, "_arm_periodic_scheduler", None)
        if scheduler is None:
            scheduler = PeriodicScheduler()
            dispatcher._arm_periodic_scheduler = scheduler
        return scheduler
