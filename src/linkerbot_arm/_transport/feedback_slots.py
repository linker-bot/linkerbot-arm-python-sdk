"""Phase position and feedback frames independently for each joint."""

import math
import threading
import time
from concurrent.futures import Future
from concurrent.futures import TimeoutError as FutureTimeout
from dataclasses import dataclass, field

from linkerbot_transport import SendOutcome, SendResult

from linkerbot_arm.exceptions import CANError, StateError, TimeoutError
from linkerbot_arm.periodic import PeriodicTask, scheduler_for

_CONTROL_WINDOW_S = 0.01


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
        return SendOutcome.FAILED if self.exception() else SendOutcome.DISPATCHED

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
    deadline: float
    max_pending_age_s: float | None
    receipt: _PositionReceipt
    admission: Future = field(default_factory=Future)
    children: list = field(default_factory=list)


class FeedbackSlots:
    """Prevalidate an arm target; send one position frame per assigned axis slot.

    A7/P7/Lite position frames can supply the sample for their axis slot.
    H75 uses separate position slots between its complete-state queries.
    """

    def __init__(self, dispatcher, interval_s, motors, *, layout="shared"):
        self.dispatcher = dispatcher
        self.interval_s = interval_s
        self.epoch = time.monotonic()
        self._lock = threading.RLock()
        self._pending = None
        self._active = False
        self._covered_until = {}
        self._slotted_receipts = {}
        self._layout = layout
        self._motors = tuple(motors)
        count = len(self._motors)
        split_wrist = layout == "p7" and count == 7 and interval_s <= 0.002
        indices = (5, 0, 1, 2, 6, 3, 4) if split_wrist else range(count)
        self._axes = {
            id(self._motors[index]): rank for rank, index in enumerate(indices)
        }
        # Reproduce the 500 Hz script's split wrist lanes. At 400 Hz the
        # earlier script places every control in the same feedback round.
        rounds = max(1, round(_CONTROL_WINDOW_S / interval_s))
        if layout == "separate":
            self._position_offsets = [
                (rank * rounds + 0.5) * interval_s / count for rank in range(count)
            ]
        else:
            self._position_offsets = [
                rank * interval_s / count
                + ((rank % rounds) * interval_s if split_wrist else 0.0)
                for rank in range(count)
            ]

    def start(self):
        tasks = []
        for motor in sorted(self._motors, key=lambda m: self._axes[id(m)]):
            key = id(motor)
            task = PeriodicTask(
                self.interval_s,
                lambda _, key=key: self._dispatch_position(key),
                ready=lambda key=key: self._awaits_axis(key),
            )
            task.next_due = self.epoch + self._position_offsets[self._axes[key]]
            tasks.append(task)
        self._active = True
        self._scheduler = scheduler_for(self.dispatcher)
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
            self.cancel_pending()
            queued = [r for r in self._slotted_receipts.values() if not r.done()]
            if queued:
                dispatcher._cancel_scheduled_frames(
                    queued, StateError("Feedback scheduling stopped")
                )
            if getattr(dispatcher, "_feedback_slots", None) is self:
                dispatcher._feedback_slots = None
        self._scheduler.remove(self)

    def cancel_pending(self, error=None, *, cancel_queued=False):
        with self._lock:
            plan, self._pending = self._pending, None
        if plan is not None:
            error = error or StateError("Scheduled position target cancelled")
            plan.receipt.seal(error)
            plan.admission.set_exception(error)
            if cancel_queued and plan.children:
                self.dispatcher._cancel_scheduled_frames(plan.children, error)

    def _awaits_axis(self, key):
        plan = self._pending
        return plan is not None and key in plan.slots

    def phase(self, axis):
        # Lite registers its query callbacks in public joint order.
        return self.phase_for(self._motors[axis])

    def phase_for(self, motor):
        return self.epoch + self._axes[id(motor)] * self.interval_s / len(self._axes)

    def covers_query(self, motor):
        return time.monotonic() < self._covered_until.get(id(motor), 0.0)

    def scheduled(self, motor):
        receipt = self._slotted_receipts.get(id(motor))
        return (
            receipt is not None and getattr(motor, "_target_receipt", None) is receipt
        )

    def submit(self, targets):
        dispatcher = self.dispatcher
        with dispatcher._target_lock, self._lock:
            if not self._active or dispatcher._motion_paused:
                raise StateError("Position scheduling is stopped")
            if self._pending is not None:
                raise StateError(
                    "A position target is already waiting for its axis slots"
                )
            now = time.monotonic()
            offsets = {
                id(target.motor): (
                    self._position_offsets[self._axes[id(target.motor)]],
                    target,
                )
                for target in targets
            }
            first_offset = min(offset for offset, _ in offsets.values())
            first = self.epoch + first_offset
            round_start = (
                self.epoch
                + max(0, math.ceil((now - first) / self.interval_s)) * self.interval_s
            )
            slots = {
                key: (round_start + offset, target)
                for key, (offset, target) in offsets.items()
            }
            last_due = max(due for due, _ in slots.values())
            budget = dispatcher._max_target_age_s
            deadline = last_due + self.interval_s
            if budget is not None:
                deadline = min(deadline, now + budget)
            if deadline <= last_due:
                raise TimeoutError(
                    "Position target age budget cannot reach all axis slots"
                )
            plan = _PositionPlan(slots, deadline, budget, _PositionReceipt(len(slots)))
            dispatcher._last_target_receipt = plan.receipt
            self._pending = plan
        self._scheduler.wake()
        try:
            plan.admission.result(timeout=max(0.0, deadline - time.monotonic()))
        except BaseException as error:
            with dispatcher._target_lock:
                if self._pending is plan:
                    if isinstance(error, FutureTimeout):
                        error = TimeoutError("Position target missed its axis slots")
                    self.cancel_pending(error, cancel_queued=True)
                    raise error
            if isinstance(error, FutureTimeout):
                # Admission may have finished while the wait was timing out.
                plan.admission.result()
                return
            raise

    def _dispatch_position(self, key):
        dispatcher = self.dispatcher
        # Periodic callbacks must not wait for a lifecycle operation holding
        # the target lock and removing this scheduler owner.
        if self._pending is None or not dispatcher._target_lock.acquire(False):
            return
        try:
            with self._lock:
                plan = self._pending
                if not self._active or plan is None or key not in plan.slots:
                    return
                due, target = plan.slots[key]
                now = time.monotonic()
                if now < due - math.ulp(now):
                    return
                expires = min(plan.deadline, due + self.interval_s)
                error = plan.receipt.failure()
            if error is not None or now >= expires:
                self.cancel_pending(
                    error or TimeoutError("Position target missed its axis slot"),
                    cancel_queued=True,
                )
                return
            if not plan.receipt.begin_send():
                self.cancel_pending(plan.receipt.failure(), cancel_queued=True)
                return
            try:
                receipt = dispatcher._send_scheduled_frame(
                    target, expires, plan.max_pending_age_s
                )
            except Exception as error:
                plan.receipt.failed_send(error)
                self.cancel_pending(error, cancel_queued=True)
                return
            plan.receipt.add(receipt)
            with self._lock:
                if self._pending is not plan:
                    # A transport fault may have detached the plan during send.
                    return
                plan.children.append(receipt)
                self._slotted_receipts[key] = receipt
                if self._layout != "separate":
                    self._covered_until[key] = due + self.interval_s
                del plan.slots[key]
                if not plan.slots:
                    self._pending = None
                    plan.receipt.seal()
                    plan.admission.set_result(None)
        finally:
            dispatcher._target_lock.release()
