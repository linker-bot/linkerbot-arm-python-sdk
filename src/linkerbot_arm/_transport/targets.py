"""Atomic motion admission shared by all arm models and CAN backends."""

import inspect
import math
import queue
import threading
import time
from concurrent.futures import TimeoutError as ReceiptTimeoutError
from contextlib import contextmanager
from dataclasses import dataclass, field

from linkerbot_transport import SendOutcome, TransmitArbiter, TransmitHealth
from linkerbot_transport.errors import QueueFullError, TransportError
from linkerbot_transport.errors import TimeoutError as TransportTimeoutError

from linkerbot_arm._transport.feedback_slots import FeedbackSlots
from linkerbot_arm.exceptions import CANError, StateError, TimeoutError, ValidationError


class _MotionTargetCancelled(TransportError):
    """An accepted motion batch explicitly discarded before transmission."""


@dataclass(frozen=True, slots=True)
class PreparedTarget:
    motor: object
    message: object
    updates: dict

    def commit(self):
        self.motor.__dict__.update(self.updates)


@dataclass(slots=True)
class _LatestPositionBatch:
    """One keyed-latest arbiter job, dispatched as a contiguous position group."""

    frames: tuple
    sent_frames: int = 0
    _started: bool = False
    _cancelled: bool = False
    _lock: object = field(default_factory=threading.Lock)

    def cancel_unstarted(self):
        # A caller changing lanes must not wait for physical I/O.
        with self._lock:
            if not self._started:
                self._cancelled = True

    def dispatch(self, send_frame):
        with self._lock:
            if self._cancelled:
                raise _MotionTargetCancelled("Position target replaced by a new command")
            self._started = True
        for frame in self.frames:
            receipt = send_frame(frame)
            if receipt.result().outcome is not SendOutcome.DISPATCHED:
                raise CANError("Position frame was not dispatched")
            self.sent_frames += 1
        return receipt


@dataclass(frozen=True, slots=True)
class MotionQueueHealth:
    """Cached queue state; accepted targets are not proof of physical delivery."""

    queue: TransmitHealth
    max_target_age_s: float | None
    last_outcome: SendOutcome | None
    last_sent_frames: int
    last_frame_count: int
    last_error: str | None


class TargetQueueMixin:
    def _init_target_queue(self):
        if (
            not hasattr(TransmitArbiter, "submit_fifo_batch")
            or "receipts"
            not in inspect.signature(TransmitArbiter.cancel_endpoint).parameters
        ):
            raise StateError(
                "This arm source requires transport FIFO-batch and selective-cancellation support; "
                "install requirements/transport.txt before opening the arm"
            )
        self._target_lock = threading.RLock()
        self._max_target_age_s = None
        self._last_target_receipt = None
        self._latest_position = None
        self._checked_condition = threading.Condition()
        self._checked_error = None
        self._motion_paused = False
        self._hold_owner = None
        self._hold_ready = False
        self._hold_receipts = []
        self._motion_receipts = set()
        self._motion_receipts_lock = threading.Lock()
        self._feedback_slots = None

    def cancel_motion_targets(self):
        """Close admission before cancelling queued motion, retaining reads/config."""
        with self._target_lock:
            self._motion_paused = True
            self._hold_ready = False
            if self._feedback_slots is not None:
                self._feedback_slots.cancel_pending(
                    _MotionTargetCancelled("Motion stopped")
                )
            with self._motion_receipts_lock:
                pending = tuple(self._motion_receipts)
            self._tx.cancel_endpoint(
                "arm", _MotionTargetCancelled("Motion stopped"), receipts=pending
            )

    def _track_motion_receipt(self, receipt):
        with self._motion_receipts_lock:
            self._motion_receipts.add(receipt)

        def discard(completed):
            with self._motion_receipts_lock:
                self._motion_receipts.discard(completed)

        receipt.add_done_callback(discard)

    @contextmanager
    def hold_motion_targets(self):
        # Only this stop/resume caller may replace the cancelled target cache.
        with self._target_lock:
            self._hold_owner = threading.get_ident()
            self._hold_receipts = []
            try:
                yield
                for receipt in self._hold_receipts:
                    result = receipt.result(timeout=1.0)
                    if result.outcome is not SendOutcome.DISPATCHED:
                        raise CANError("Stop hold was not dispatched")
                self._hold_ready = True
            finally:
                self._hold_owner = None
                self._hold_receipts = []

    def resume_motion_targets(self, *, require_hold=False):
        with self._target_lock:
            if require_hold and self._motion_paused and not self._hold_ready:
                raise StateError(
                    "Position hold was not dispatched; retry emergency_stop() "
                    "with fresh position feedback before resuming"
                )
            self._motion_paused = False

    def _fail_checked_sends(self, error):
        # An in-flight receipt may finish only after a fault callback returns.
        # Wake its caller before callbacks try to acquire the caller's locks.
        slots = getattr(self, "_feedback_slots", None)
        if slots is not None:
            slots.cancel_pending(error)
        with self._checked_condition:
            if self._checked_error is None:
                self._checked_error = error
            self._checked_condition.notify_all()

    def _send_checked(self, message, *, timeout_s=1.0):
        """Wait for one lifecycle frame to reach the physical backend.

        Retain FIFO order and capacity, but do not apply target-age admission.
        A queued command which has not started by the deadline must expire;
        an already in-flight frame cannot be retracted.
        """
        if (
            isinstance(timeout_s, bool)
            or not isinstance(timeout_s, (int, float))
            or not math.isfinite(timeout_s)
            or timeout_s <= 0
        ):
            raise ValidationError("checked-send timeout must be finite and positive")
        deadline = time.monotonic() + timeout_s
        try:
            receipt = self._submit_target_frames((message,), deadline_at_s=deadline)

            def completed(_):
                with self._checked_condition:
                    self._checked_condition.notify_all()

            receipt.add_done_callback(completed)
            with self._checked_condition:
                ready = self._checked_condition.wait_for(
                    lambda: receipt.done() or self._checked_error is not None,
                    timeout=max(0.0, deadline - time.monotonic()),
                )
                if self._checked_error is not None:
                    raise self._checked_error
                if not ready:
                    raise ReceiptTimeoutError("physical backend did not complete")
            result = receipt.result(timeout=0)
            if result.outcome is not SendOutcome.DISPATCHED:
                raise CANError(f"Lifecycle frame was not dispatched: {result.outcome}")
        except QueueFullError as error:
            raise queue.Full() from error
        except (ReceiptTimeoutError, TransportTimeoutError) as error:
            raise TimeoutError(f"Lifecycle CAN send timed out: {error}") from error
        except TransportError as error:
            raise CANError(str(error)) from error
        except Exception as error:
            raise CANError(f"Lifecycle CAN send failed: {error}") from error

    def set_motion_queue_policy(self, *, max_target_age_s=None):
        """Opt in to rejecting stale queues and expiring unstarted targets.

        None disables the optional age limit. Control/configuration messages
        are never discarded by this policy; close always remains available.
        """
        if max_target_age_s is not None and (
            isinstance(max_target_age_s, bool)
            or not isinstance(max_target_age_s, (int, float))
            or not math.isfinite(max_target_age_s)
            or max_target_age_s <= 0
        ):
            raise ValidationError(
                "max_target_age_s must be finite and positive or None"
            )
        with self._target_lock:
            self._max_target_age_s = max_target_age_s

    def send_targets(self, targets, *, enforce_age=True):
        targets = tuple(targets)
        with self._target_lock:
            holding = self._hold_owner == threading.get_ident()
            if self._motion_paused and not holding:
                raise StateError("Motion stopped; call resume() before new targets")
            if self._feedback_slots is not None:
                # A direct move/hold must not be followed by an older target
                # waiting to enter the FIFO at the next feedback round.
                self._feedback_slots.cancel_pending(cancel_queued=True)
            self._cancel_unstarted_latest_position()
            budget = self._max_target_age_s if enforce_age else None
            deadline = None if budget is None else time.monotonic() + budget
            receipt = self._queue_position_frames(
                (target.message for target in targets), deadline, budget
            )
            self._track_motion_receipt(receipt)
            if holding:
                self._hold_receipts.append(receipt)
            # Every parameter/model was constructed before admission. Neither
            # rejected batches nor failed encodings modify accepted-target state.
            for target in targets:
                target.commit()
                target.motor._target_receipt = receipt
            self._last_target_receipt = receipt
            return receipt

    @staticmethod
    def _dispatch_arm_work(work, send_frame):
        if isinstance(work, _LatestPositionBatch):
            return work.dispatch(send_frame)
        return send_frame(work)

    def _cancel_unstarted_latest_position(self):
        # Caller holds the target lock. The transport still owns its receipt;
        # dispatch of the invalidated job cannot write any motor frames.
        if self._latest_position is not None:
            self._latest_position[1].cancel_unstarted()

    def send_latest_targets(self, targets):
        with self._target_lock:
            if self._motion_paused:
                raise StateError("Motion stopped; call resume() before new targets")
            budget = self._max_target_age_s
            deadline = None if budget is None else time.monotonic() + budget
            batch = _LatestPositionBatch(tuple(target.message for target in targets))
            try:
                receipt = self._tx.submit_latest(
                    batch,
                    endpoint_id="arm",
                    command_family="joint-position",
                    deadline_at_s=deadline,
                )
            except QueueFullError as error:
                raise queue.Full() from error
            except TransportTimeoutError as error:
                raise TimeoutError(str(error)) from error
            except TransportError as error:
                raise CANError(*error.args) from error
            self._track_motion_receipt(receipt)
            for target in targets:
                target.commit()
                target.motor._target_receipt = receipt
            self._latest_position = receipt, batch
            self._last_target_receipt = receipt

    def _queue_position_frames(self, frames, deadline, budget):
        try:
            return self._submit_target_frames(
                frames, deadline_at_s=deadline, max_pending_age_s=budget
            )
        except QueueFullError as error:
            raise queue.Full() from error
        except TransportTimeoutError as error:
            raise TimeoutError(str(error)) from error
        except TransportError as error:
            raise CANError(*error.args) from error

    def _send_scheduled_frame(self, target, deadline, budget):
        # Caller holds the admission lock. Only the real per-axis receipt may
        # credit a reply or refresh a P7 watchdog target.
        if self._motion_paused:
            raise StateError("Motion stopped; call resume() before new targets")
        receipt = self._queue_position_frames((target.message,), deadline, budget)
        self._track_motion_receipt(receipt)
        target.commit()
        target.motor._target_receipt = receipt
        return receipt

    def _cancel_scheduled_frames(self, receipts, error):
        self._tx.cancel_endpoint("arm", error, receipts=tuple(receipts))

    def send_heartbeat(self, motor, build_message):
        # Serialize heartbeat admission with group admission: a heartbeat cannot
        # revive an expired/failed target or overtake a newer accepted target.
        with self._target_lock:
            if self._motion_paused and not self._hold_ready:
                return
            previous = getattr(motor, "_target_receipt", None)
            if previous is not None and previous.outcome is not SendOutcome.DISPATCHED:
                return
            heartbeat = getattr(motor, "_heartbeat_receipt", None)
            if heartbeat is not None and not heartbeat.done():
                return
            budget = self._max_target_age_s
            try:
                motor._heartbeat_receipt = self._submit_target_frames(
                    (build_message(),),
                    deadline_at_s=None if budget is None else time.monotonic() + budget,
                    max_pending_age_s=budget,
                )
                self._track_motion_receipt(motor._heartbeat_receipt)
            except (QueueFullError, TransportTimeoutError):
                # The next scheduled heartbeat retries; never build a backlog
                # of stale holds while a target is still waiting to dispatch.
                return

    def get_motion_health(self):
        with self._target_lock:
            budget = self._max_target_age_s
            receipt = self._last_target_receipt
            latest = self._latest_position
            batch = latest[1] if latest and latest[0] is receipt else None
        error = receipt.exception() if receipt is not None and receipt.done() else None
        # Receipt state is read without holding the admission lock.
        sent_frames = frame_count = 0
        if batch is not None:
            sent_frames, frame_count = batch.sent_frames, len(batch.frames)
        elif receipt is not None:
            sent_frames, frame_count = receipt.sent_frames, receipt.frame_count
        return MotionQueueHealth(
            queue=self._tx.get_health(),
            max_target_age_s=budget,
            last_outcome=None if receipt is None else receipt.outcome,
            last_sent_frames=sent_frames,
            last_frame_count=frame_count,
            last_error=None if error is None else str(error),
        )


def send_checked(dispatcher, message):
    """Observe physical delivery on built-in backends; retain custom adapters.

    Custom single-message dispatchers keep their existing synchronous send
    contract. Only built-in dispatchers own the SDK's asynchronous FIFO.
    """
    if isinstance(dispatcher, TargetQueueMixin):
        dispatcher._send_checked(message)
    else:
        dispatcher.send(message)


def submit_targets(targets, *, enforce_age=True, use_feedback_slot=False, latest=False):
    """Dispatch prevalidated targets, using native batching when available."""
    targets = tuple(targets)
    if not targets:
        return
    dispatcher = targets[0].motor._dispatcher
    if any(t.motor._dispatcher is not dispatcher for t in targets):
        raise ValidationError("a target batch must belong to one arm connection")
    if isinstance(dispatcher, TargetQueueMixin):
        slots = getattr(dispatcher, "_feedback_slots", None)
        # A low-rate telemetry plan must not hold the motion admission lock
        # for a long polling period. Keep the normal immediate batch path.
        if (
            use_feedback_slot
            and enforce_age
            and slots is not None
            and slots.interval_s <= 0.01
        ):
            try:
                with dispatcher._target_lock:
                    slots.submit(targets)
                    dispatcher._cancel_unstarted_latest_position()
            except _MotionTargetCancelled as error:
                raise StateError("Motion stopped; call resume() before new targets") from error
        elif latest:
            dispatcher.send_latest_targets(targets)
        else:
            dispatcher.send_targets(targets, enforce_age=enforce_age)
    else:
        # Compatibility with user-supplied test/custom dispatchers. Built-in
        # legacy and managed dispatchers both take the atomic path above.
        for target in targets:
            dispatcher.send(target.message)
            target.commit()


def submit_position_targets(targets):
    """Submit a stream target; use feedback slots when available."""
    submit_targets(targets, use_feedback_slot=True, latest=True)


def start_feedback_slots(dispatcher, interval_s, motors, *, layout="shared"):
    # Custom dispatchers retain synchronous submission.
    if not isinstance(dispatcher, TargetQueueMixin):
        return None
    slots = FeedbackSlots(dispatcher, interval_s, motors, layout=layout)
    slots.start()
    return slots


def stop_feedback_slots(dispatcher):
    slots = active_feedback_slots(dispatcher)
    if slots is not None:
        slots.close()


def active_feedback_slots(dispatcher):
    slots = getattr(dispatcher, "_feedback_slots", None)
    return slots if isinstance(slots, FeedbackSlots) else None


class ArmMotionQueueMixin:
    def _pause_motion_targets(self):
        self._motion_timer._halted = True
        self._motion_timer.cancel()
        dispatcher = getattr(self, "_can_dispatcher", None)
        if isinstance(dispatcher, TargetQueueMixin):
            dispatcher.cancel_motion_targets()

    @contextmanager
    def _holding_targets(self):
        dispatcher = getattr(self, "_can_dispatcher", None)
        if isinstance(dispatcher, TargetQueueMixin):
            with dispatcher.hold_motion_targets():
                yield
        else:
            yield

    def _release_motion_targets(self, *, require_hold=False):
        dispatcher = getattr(self, "_can_dispatcher", None)
        if isinstance(dispatcher, TargetQueueMixin):
            dispatcher.resume_motion_targets(require_hold=require_hold)
        self._motion_timer._halted = False

    def _has_cancelled_motion_target(self):
        dispatcher = getattr(self, "_can_dispatcher", None)
        if not isinstance(dispatcher, TargetQueueMixin):
            return False
        with dispatcher._target_lock:
            receipt = dispatcher._last_target_receipt
        return (
            receipt is not None
            and receipt.done()
            and isinstance(receipt.exception(), _MotionTargetCancelled)
        )

    @staticmethod
    def _fresh_hold_angle(motor):
        if not isinstance(motor._dispatcher, TargetQueueMixin):
            position = motor.angle.angle
            if not math.isfinite(position):
                raise StateError(f"Motor {motor._id} position is non-finite")
            return position
        sample = motor._feedback
        received = sample.angle_received_at
        if (
            received is None
            or not math.isfinite(sample.angle)
            or not 0 <= time.monotonic() - received <= 0.5
        ):
            raise StateError(
                f"Motor {motor._id} position feedback is stale; hold unconfirmed"
            )
        return sample.angle

    def _require_direct_target(self):
        self._motion_timer._require_admission()
        if (
            getattr(self, "_closed", False)
            or getattr(self, "_closing", False)
            or getattr(self, "_bus_error", None) is not None
        ):
            raise StateError("Arm connection is unavailable")
        if self.is_moving():
            raise StateError("Cannot submit external targets during an SDK motion")
        for motor in self._motors:
            if not getattr(motor, "_enabled", False):
                raise StateError(f"Motor {motor._id} is not enabled")

    def resume(self) -> None:
        """Reopen target admission without writing to any drive or replaying targets."""
        with self._motion_timer._lock:
            if not self._motion_timer._halted:
                return
            if self.is_moving():
                raise StateError("Motion worker is still active; wait for cleanup")
            if not self._read_feedback().is_fresh(0.5):
                raise StateError("Resume requires fresh complete feedback")
            for motor in self._motors:
                if not getattr(motor, "_enabled", False):
                    raise StateError(f"Motor {motor._id} is not enabled")
                if getattr(motor, "_fault_code", 0):
                    raise StateError(f"Motor {motor._id} has a fault")
            reset = getattr(self, "_reset_stream_target", None)
            if reset is not None:
                reset()
            self._release_motion_targets(require_hold=True)

    def set_motion_queue_policy(self, *, max_target_age_s=None):
        self._can_dispatcher.set_motion_queue_policy(max_target_age_s=max_target_age_s)

    def get_motion_health(self) -> MotionQueueHealth:
        return self._can_dispatcher.get_motion_health()
