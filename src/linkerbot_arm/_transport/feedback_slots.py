"""Phase position and feedback frames independently for each joint."""

import math
import threading
import time
from concurrent.futures import Future
from dataclasses import dataclass, field

from linkerbot_transport import SendOutcome, SendReceipt, SendResult
from linkerbot_transport.errors import QueueFullError
from linkerbot_transport.errors import TimeoutError as TransportTimeoutError

from linkerbot_arm.exceptions import CANError, StateError, TimeoutError
from linkerbot_arm.periodic import PeriodicTask, scheduler_for

_INITIAL_CONTROL_PERIOD_S = 0.01


class _PositionReceipt(Future):
    """Collect real transport receipts without holding the target lock on TX."""

    def __init__(self, frame_count):
        super().__init__()
        self.frame_count = frame_count
        self.sent_frames = 0
        self.accepted_at_s = time.monotonic()
        self._children = 0
        self._sealed = False
        self._error = None
        self._last_success = None
        self._lock = threading.Lock()
        self.set_running_or_notify_cancel()

    @property
    def outcome(self):
        if not self.done():
            return None
        return SendOutcome.FAILED if self.exception() else self.result().outcome

    def supersede(self):
        # Only a target with zero admitted frames may be replaced.
        self.set_result(
            SendResult(
                SendOutcome.SUPERSEDED, 0, self.accepted_at_s, None, time.monotonic()
            )
        )

    def begin_send(self):
        with self._lock:
            if self._sealed or self._error is not None:
                return False
            self._children += 1
            return True

    def add(self, receipt):
        receipt.add_done_callback(self._finished)

    def failed_send(self, error):
        with self._lock:
            self._error = self._error or error
            self._children -= 1
            self._complete()

    def _finished(self, receipt):
        error = receipt.exception()
        result = None if error else receipt.result()
        with self._lock:
            if result is not None and result.outcome is SendOutcome.DISPATCHED:
                self.sent_frames += 1
                self._last_success = result
            else:
                self._error = (
                    self._error
                    or error
                    or CANError("Scheduled position frame was not dispatched")
                )
            self._children -= 1
            self._complete()

    def seal(self, error=None):
        with self._lock:
            self._error = self._error or error
            self._sealed = True
            self._complete()

    def failure(self):
        with self._lock:
            return self._error

    def _complete(self):
        if not self._sealed or self._children or self.done():
            return
        if self._error is not None:
            self.set_exception(self._error)
        else:
            result = self._last_success
            self.set_result(
                SendResult(
                    SendOutcome.DISPATCHED,
                    result.generation,
                    self.accepted_at_s,
                    result.claimed_at_s,
                    result.completed_at_s,
                    result.claimed_order,
                )
            )


@dataclass
class _PositionPlan:
    slots: dict
    budget: float | None
    receipt: _PositionReceipt
    children: list = field(default_factory=list)


class FeedbackSlots:
    """One phase grid per arm; a slot selects a target or a complete read."""

    def __init__(self, dispatcher, interval_s, motors, *, layout="shared"):
        self.dispatcher = dispatcher
        self.interval_s = interval_s
        self.epoch = time.monotonic()
        self._lock = threading.RLock()
        self._active = False
        self._pending = None
        self._waiting = None
        self._last_submit = None
        self._slotted_receipts = {}
        self._separate = layout == "separate"
        self._motors = tuple(motors)
        self._axes = {id(motor): rank for rank, motor in enumerate(self._motors)}
        self._spacing = interval_s / len(self._motors)

    def start(self):
        self._scheduler = scheduler_for(self.dispatcher)
        self._active = True
        if self._separate:
            tasks = [
                self._task(rank, None, half_step=True)
                for rank in range(len(self._motors))
            ]
            try:
                self._scheduler.replace(self, tasks)
            except BaseException:
                self._active = False
                raise
        self.dispatcher._feedback_slots = self

    def close(self):
        dispatcher = self.dispatcher
        with dispatcher._target_lock:
            with self._lock:
                self._active = False
            self.cancel_pending(cancel_queued=True)
            queued = [r for r in self._slotted_receipts.values() if not r.done()]
            if queued:
                dispatcher._cancel_scheduled_frames(
                    queued, StateError("Feedback scheduling stopped")
                )
            if getattr(dispatcher, "_feedback_slots", None) is self:
                dispatcher._feedback_slots = None
        if self._separate:
            self._scheduler.remove(self)

    def cancel_pending(self, error=None, *, cancel_queued=False):
        error = error or StateError("Scheduled position target cancelled")
        with self._lock:
            plans = self._pending, self._waiting
            self._pending = self._waiting = self._last_submit = None
        for plan in plans:
            if plan is not None:
                plan.receipt.seal(error)
                if cancel_queued and plan.children:
                    self.dispatcher._cancel_scheduled_frames(plan.children, error)

    def phase_for(self, motor):
        return self.epoch + self._axes[id(motor)] * self._spacing

    def scheduled(self, motor):
        receipt = self._slotted_receipts.get(id(motor))
        return (
            receipt is not None and getattr(motor, "_target_receipt", None) is receipt
        )

    def query_task(self, motor, read):
        rank = self._axes[id(motor)]
        # H75 has a separate control lane; its position frame cannot replace
        # the 0x94 state request.
        return self._task(rank, read)

    def _task(self, rank, read, *, half_step=False):
        offset = 0.5 if half_step else 0.0
        pending_read = None

        def tick(notify, due):
            nonlocal pending_read
            if not self._active:
                return None
            if half_step or not self._separate:
                slot = round((due - self.epoch) / self._spacing - offset)
                if self._dispatch_position(slot, due):
                    return None
            if read is None or (pending_read is not None and not pending_read.done()):
                return None
            try:
                receipt = read(notify, due + self.interval_s)
            except (QueueFullError, TransportTimeoutError):
                # No room for this read within the slot; its successor stays
                # on the grid. Stale feedback is reported by the model.
                return None
            pending_read = receipt if isinstance(receipt, SendReceipt) else None
            return receipt

        task = PeriodicTask(
            self.interval_s,
            tick,
            clocked=True,
            ready=(lambda: self._pending is not None) if half_step else None,
        )
        task.next_due = self.epoch + (rank + offset) * self._spacing
        return task

    def submit(self, targets):
        dispatcher = self.dispatcher
        with dispatcher._target_lock, self._lock:
            if not self._active or dispatcher._motion_paused:
                raise StateError("Position scheduling is stopped")
            now = time.monotonic()
            in_progress = self._pending is not None and bool(self._pending.children)
            budget = dispatcher._max_target_age_s
            # When a group has begun, admit a whole successor without
            # replacing its unsent axes. The queue holds at most one successor.
            earliest = now
            if in_progress:
                last_due = max(due for due, _ in self._pending.slots.values())
                earliest = max(earliest, math.nextafter(last_due, math.inf))
            offset = self._spacing / 2 if self._separate else 0.0
            first = self.epoch + offset
            count = len(self._motors)
            if self._separate:
                start = max(0, math.ceil((earliest - first) / self._spacing))
            else:
                start = max(0, math.ceil((earliest - first) / self.interval_s)) * count
            if self._pending is not None and not in_progress:
                pending_slot = min(self._pending.slots)
                pending_due, _ = self._pending.slots[pending_slot]
                if now < pending_due:
                    # Replace the values, not their reserved start time.
                    start = pending_slot
            window_slots = count
            if self._separate:
                # Keep historical C100 midpoints; adapt the spread to a
                # faster caller at half-slot resolution. Rounding each axis
                # to a whole query round can cap C150 at 133 Hz with F400.
                period = _INITIAL_CONTROL_PERIOD_S
                if self._last_submit is not None:
                    period = min(period, now - self._last_submit)
                window_slots = max(count, round(period / self._spacing))
            slots = {}
            for target in targets:
                slot = start + round(
                    self._axes[id(target.motor)] * window_slots / count
                )
                slots[slot] = (first + slot * self._spacing, target)
            receipt = _PositionReceipt(len(slots))
            if budget is not None and max(due for due, _ in slots.values()) >= (
                receipt.accepted_at_s + budget
            ):
                raise TimeoutError(
                    "Position target age budget cannot reach all axis slots"
                )
            plan = _PositionPlan(slots, budget, receipt)
            if in_progress:
                if self._waiting is not None:
                    self._waiting.receipt.supersede()
                self._waiting = plan
            else:
                if self._pending is not None:
                    self._pending.receipt.supersede()
                self._pending = plan
            dispatcher._last_target_receipt = receipt
            self._last_submit = now
        self._scheduler.wake()

    def _finish(self, plan, error=None):
        self._pending, self._waiting = self._waiting, None
        plan.receipt.seal(error)
        if error is not None and plan.children:
            self.dispatcher._cancel_scheduled_frames(plan.children, error)

    def _dispatch_position(self, slot, due):
        dispatcher = self.dispatcher
        # Never wait behind stop/close while running on the periodic worker.
        if self._pending is None or not dispatcher._target_lock.acquire(False):
            return False
        try:
            with self._lock:
                if not self._active or self._pending is None:
                    return False
                now = time.monotonic()
                plan = self._pending
                earliest_slot = min(plan.slots)
                first_due, _ = plan.slots[earliest_slot]
                expires = first_due + self.interval_s
                if plan.budget is not None:
                    expires = min(expires, plan.receipt.accepted_at_s + plan.budget)
                error = plan.receipt.failure()
                if error is not None or now >= expires:
                    self._finish(
                        plan,
                        error or TimeoutError("Position target missed its axis slot"),
                    )
                    return False
                item = plan.slots.get(slot)
                if item is None:
                    return False
                target = item[1]
                previous = self._slotted_receipts.get(id(target.motor))
                if previous is not None and not previous.done():
                    self._finish(
                        plan, TimeoutError("Previous position frame is still pending")
                    )
                    return False
                if not plan.receipt.begin_send():
                    self._finish(plan, plan.receipt.failure())
                    return False
                expires = due + self.interval_s
                if plan.budget is not None:
                    expires = min(expires, plan.receipt.accepted_at_s + plan.budget)
                try:
                    receipt = dispatcher._send_scheduled_frame(
                        target, expires, plan.budget
                    )
                except Exception as error:
                    plan.receipt.failed_send(error)
                    if self._pending is plan:
                        self._finish(plan, error)
                    return False
                plan.receipt.add(receipt)
                if self._pending is plan:
                    plan.children.append(receipt)
                    self._slotted_receipts[id(target.motor)] = receipt
                    del plan.slots[slot]
                    if not plan.slots:
                        self._finish(plan)
                return True
        finally:
            dispatcher._target_lock.release()
