"""Atomic motion admission shared by all arm models and CAN backends."""

import inspect
import math
import queue
import struct
import threading
import time
from collections.abc import Mapping
from concurrent.futures import TimeoutError as ReceiptTimeoutError
from contextlib import contextmanager
from dataclasses import dataclass, field

from linkerbot_transport import SendOutcome, TransmitArbiter, TransmitHealth
from linkerbot_transport.errors import QueueFullError, TransportError
from linkerbot_transport.errors import TimeoutError as TransportTimeoutError

from linkerbot_arm._transport.feedback_slots import FeedbackSlots
from linkerbot_arm.enable_state import (
    _ENABLE_WAIT_SLICE_S,
    _active_enable,
    _ArmEnableStateMixin,
    _check_enable,
    _enable_sleep,
    _EnableInterrupted,
    _warn_enable,
)
from linkerbot_arm.exceptions import (
    CANError,
    StateError,
    TimeoutError,
    ValidationError,
    _CheckedSendTimeout,
)

_HOLD_DISPATCH_TIMEOUT_S = 1.0


class _MotionTargetCancelled(TransportError):
    """An accepted motion batch explicitly discarded before transmission."""


@dataclass(frozen=True, slots=True)
class _EnableFrame:
    frame: object
    stopped: threading.Event
    claimed: threading.Event = field(default_factory=threading.Event)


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
                raise _MotionTargetCancelled(
                    "Position target replaced by a new command"
                )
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
        self._hold_deadline = None
        self._hold_ready = False
        self._held_motor_ids = set()
        self._hold_receipts = []
        self._motion_receipts = set()
        self._motion_receipts_lock = threading.Lock()
        self._feedback_slots = None

    def cancel_motion_targets(self):
        """Close admission before cancelling queued motion, retaining reads/config."""
        with self._target_lock:
            self._motion_paused = True
            self._hold_ready = False
            self._held_motor_ids.clear()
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
    def hold_motion_targets(self, *, report_failures=False):
        # Only this stop/resume caller may replace the cancelled target cache.
        with self._target_lock:
            self._hold_owner = threading.get_ident()
            deadline = self._hold_deadline = time.monotonic() + _HOLD_DISPATCH_TIMEOUT_S
            self._hold_receipts = []
            self._hold_ready = False
            self._held_motor_ids.clear()
            failures = []
            try:
                yield failures
                for receipt, motor_ids in self._hold_receipts:
                    try:
                        if _active_enable.get() is not None:
                            while not receipt.done() and time.monotonic() < deadline:
                                _enable_sleep(_ENABLE_WAIT_SLICE_S)
                            _check_enable()
                        result = receipt.result(
                            timeout=max(0.0, deadline - time.monotonic())
                        )
                        if result.outcome is not SendOutcome.DISPATCHED:
                            raise CANError("Stop hold was not dispatched")
                        self._held_motor_ids.update(motor_ids)
                    except _EnableInterrupted:
                        raise
                    except Exception as error:
                        if not report_failures:
                            raise
                        ids = ", ".join(map(str, motor_ids))
                        failures.append(
                            f"CAN ID {ids}: {error or 'dispatch timed out'}"
                        )
                if report_failures and failures:
                    raise StateError(
                        "Position hold unconfirmed: " + "; ".join(failures)
                    )
                self._hold_ready = not failures
            finally:
                self._hold_owner = None
                self._hold_deadline = None
                self._hold_receipts = []

    def resume_motion_targets(self, *, require_hold=False, motor_ids=()):
        with self._target_lock:
            if (
                require_hold
                and self._motion_paused
                and (
                    not self._hold_ready
                    or not self._held_motor_ids.issuperset(motor_ids)
                )
            ):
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
        stopped = _active_enable.get()
        try:
            _check_enable()
            frame = message if stopped is None else _EnableFrame(message, stopped)
            receipt = self._submit_target_frames((frame,), deadline_at_s=deadline)

            def completed(_):
                with self._checked_condition:
                    self._checked_condition.notify_all()

            receipt.add_done_callback(completed)
            try:
                with self._checked_condition:
                    while not receipt.done() and self._checked_error is None:
                        _check_enable()
                        remaining = deadline - time.monotonic()
                        if remaining <= 0:
                            raise ReceiptTimeoutError(
                                "physical backend did not complete"
                            )
                        self._checked_condition.wait(
                            remaining
                            if stopped is None
                            else min(remaining, _ENABLE_WAIT_SLICE_S)
                        )
                    _check_enable()
                    if self._checked_error is not None:
                        raise self._checked_error
            except _EnableInterrupted as error:
                try:
                    self._tx.cancel_endpoint(
                        "arm",
                        _MotionTargetCancelled("Enable interrupted"),
                        receipts=(receipt,),
                        timeout_s=_ENABLE_WAIT_SLICE_S,
                    )
                except TransportTimeoutError:
                    # A claimed CAN write cannot be retracted. A subsequent
                    # hold follows it in FIFO order and uses measured position.
                    pass
                error.may_have_sent = frame.claimed.is_set()
                raise
            result = receipt.result(timeout=0)
            if result.outcome is not SendOutcome.DISPATCHED:
                raise CANError(f"Lifecycle frame was not dispatched: {result.outcome}")
        except _EnableInterrupted:
            raise
        except QueueFullError as error:
            raise queue.Full() from error
        except (ReceiptTimeoutError, TransportTimeoutError) as error:
            raise _CheckedSendTimeout(
                f"Lifecycle CAN send timed out: {error}"
            ) from error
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
            # Expire unstarted holds when the stop waiter gives up. The normal
            # queue-age policy may not reject a measured-position hold.
            budget = self._max_target_age_s if enforce_age and not holding else None
            deadline = (
                self._hold_deadline
                if holding
                else None
                if budget is None
                else time.monotonic() + budget
            )
            frames = (target.message for target in targets)
            stopped = _active_enable.get()
            if stopped is not None:
                _check_enable()
                frames = (_EnableFrame(frame, stopped) for frame in frames)
            receipt = self._queue_position_frames(frames, deadline, budget)
            self._track_motion_receipt(receipt)
            if holding:
                self._hold_receipts.append(
                    (receipt, tuple(t.motor._id for t in targets))
                )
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
        if isinstance(work, _EnableFrame):
            # Claim first. A cancellation which observes an unclaimed frame
            # cannot be followed by that frame reaching the physical backend.
            work.claimed.set()
            if work.stopped.is_set():
                raise _MotionTargetCancelled("Enable interrupted before dispatch")
            work = work.frame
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
            if self._motion_paused and motor._id not in self._held_motor_ids:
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
    _check_enable()
    if isinstance(dispatcher, TargetQueueMixin):
        dispatcher._send_checked(message)
    else:
        dispatcher.send(message)


def submit_targets(targets, *, enforce_age=True, use_feedback_slot=False, latest=False):
    """Dispatch prevalidated targets, using native batching when available."""
    _check_enable()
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
                raise StateError(
                    "Motion stopped; call resume() before new targets"
                ) from error
        elif latest:
            dispatcher.send_latest_targets(targets)
        else:
            dispatcher.send_targets(targets, enforce_age=enforce_age)
    else:
        # Compatibility with user-supplied test/custom dispatchers. Built-in
        # legacy and managed dispatchers both take the atomic path above.
        for target in targets:
            _check_enable()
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


class ArmMotionQueueMixin(_ArmEnableStateMixin):
    @contextmanager
    def _enable_scope(self):
        timer = self._motion_timer
        stopped = threading.Event()
        with timer._enable_lock:
            if timer._enable_cancel is not None or timer._stops_in_progress:
                raise StateError("An enable or software stop is already in progress")
            timer._enable_cancel = stopped
        token = _active_enable.set(stopped)
        try:
            with timer._lock:
                _check_enable()
                yield
                _check_enable()
        except _EnableInterrupted as error:
            raise StateError(str(error)) from error
        finally:
            _active_enable.reset(token)
            with timer._enable_lock:
                timer._enable_cancel = None

    @contextmanager
    def _software_stop(self):
        timer = self._motion_timer
        with timer._enable_lock:
            timer._halted = True
            timer._cancel_event.set()
            timer._stops_in_progress += 1
            if timer._enable_cancel is not None:
                timer._enable_cancel.set()
        token = _active_enable.set(None)
        try:
            # A caller may be preparing a target under the motion lock.
            # Close and drain the position queue before waiting for that lock.
            try:
                self._cancel_queued_motion_targets()
            finally:
                timer.cancel()
            with timer._lock:
                yield
        finally:
            _active_enable.reset(token)
            with timer._enable_lock:
                timer._stops_in_progress -= 1

    @staticmethod
    def _needs_stop_hold(motor):
        if getattr(motor, "_enable_pending", False):
            return True
        sample = getattr(motor, "_enable_feedback", None)
        if sample is not None and sample.enabled is False:
            return False
        return getattr(motor, "_enabled", False) or getattr(
            motor, "_enable_seen_active", False
        )

    def _joint_mode(self, i):
        verified = getattr(self, "_verified_control_modes", None)
        if verified is not None:
            return verified[i]
        modes = getattr(self, "_control_modes", None)
        return modes[i] if modes is not None else getattr(self, "_control_mode", None)

    def _configure_position_drives(self, mode):
        modes = [self._joint_mode(i) for i in range(len(self._motors))]
        self._verified_control_modes = modes
        for i, motor in enumerate(self._motors):
            modes[i] = None
            motor.set_control_mode(mode)
            modes[i] = mode
        self._control_mode = mode

    def _joint_motion_block(self, i, *, position=True):
        motor = self._motors[i]
        sample = getattr(motor, "_enable_feedback", None)
        if getattr(motor, "_fault_code", 0) or (
            sample is not None and sample.fault_code
        ):
            return "faulted"
        enabled = getattr(motor, "_enabled", False)
        if (
            enabled is None
            or getattr(motor, "_enable_pending", False)
            or (sample is not None and sample.enabled is None)
        ):
            return "enable_unconfirmed"
        if not enabled or (sample is not None and sample.enabled is False):
            return "disabled"
        mode = self._joint_mode(i)
        if mode is None:
            return "mode_unknown"
        if position:
            # Arm models import their transport before loading the arm package.
            from linkerbot_arm.arm.common import ControlMode

            if mode not in (ControlMode.PP, ControlMode.CSP):
                return "position_mode_required"
        return None

    def _require_joints_ready(self, indices=None, *, position=True):
        if (
            getattr(self, "_closed", False)
            or getattr(self, "_bus_error", None) is not None
            or (
                getattr(self, "_closing", False)
                and not self._motion_timer._is_worker_thread()
            )
        ):
            raise StateError("Arm connection is unavailable")
        messages = {
            "disabled": "is not enabled",
            "enable_unconfirmed": "is not enabled (no confirmation)",
            "faulted": "has a fault",
            "mode_unknown": "control mode is unknown",
            "position_mode_required": "requires PP or CSP mode",
            "brake_release_pending": "brake release send is unconfirmed; call enable()",
        }
        if indices is None:
            indices = range(len(self._motors))
        for i in indices:
            reason = self._joint_motion_block(i, position=position)
            if reason:
                raise StateError(
                    f"J{i + 1} motor {self._motors[i]._id} {messages[reason]}"
                )

    def _hold_possible_joints(self, hold):
        with self._holding_targets(report_failures=True) as failures:
            for i, motor in enumerate(self._motors):
                if not self._needs_stop_hold(motor):
                    continue
                try:
                    mode = self._joint_mode(i)
                    if mode is None:
                        raise StateError("control mode is unknown")
                    hold(i, motor, mode)
                except Exception as error:
                    failures.append(f"J{i + 1} (CAN ID {motor._id}): {error}")

    def _hold_position_drives(self):
        self._hold_possible_joints(
            lambda i, motor, mode: motor.set_angle(self._fresh_hold_angle(motor))
        )

    def _prepare_position_hold(self, i, motor):
        return motor._prepare_angle(self._fresh_hold_angle(motor))

    def _seed_enable_positions(self, indices):
        """Replace stale drive references before enabling the recoverable axes."""
        ready, targets = [], []
        with self._holding_targets() as unavailable:
            for i in indices:
                motor = self._motors[i]
                try:
                    target = self._prepare_position_hold(i, motor)
                except (StateError, ValidationError) as error:
                    unavailable.append(f"J{i + 1} (CAN ID {motor._id})")
                    _warn_enable(motor, f"position hold unavailable: {error}")
                    continue
                ready.append(i)
                targets.append(target)
            submit_targets(targets, enforce_age=False)
        return ready

    def _pause_motion_targets(self):
        self._motion_timer._halted = True
        self._motion_timer.cancel()
        self._cancel_queued_motion_targets()

    def _cancel_queued_motion_targets(self):
        dispatcher = getattr(self, "_can_dispatcher", None)
        if isinstance(dispatcher, TargetQueueMixin):
            dispatcher.cancel_motion_targets()

    @contextmanager
    def _holding_targets(self, *, report_failures=False):
        dispatcher = getattr(self, "_can_dispatcher", None)
        if isinstance(dispatcher, TargetQueueMixin):
            with dispatcher.hold_motion_targets(
                report_failures=report_failures
            ) as failures:
                yield failures
        else:
            failures = []
            yield failures
            if report_failures and failures:
                raise StateError("Position hold unconfirmed: " + "; ".join(failures))

    def _release_motion_targets(self, *, require_hold=False):
        dispatcher = getattr(self, "_can_dispatcher", None)
        timer = self._motion_timer
        with timer._enable_lock:
            if timer._stops_in_progress:
                if require_hold:
                    raise StateError("Software stop is still in progress")
                return
            if isinstance(dispatcher, TargetQueueMixin):
                dispatcher.resume_motion_targets(
                    require_hold=require_hold,
                    motor_ids=(motor._id for motor in self._motors),
                )
            timer._halted = False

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
            try:
                position = motor.angle.angle
            except AttributeError as error:
                raise StateError(
                    f"Motor {motor._id} position feedback is unavailable"
                ) from error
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

    def _require_direct_target(self, indices=None):
        self._motion_timer._require_admission()
        if (
            getattr(self, "_closed", False)
            or getattr(self, "_closing", False)
            or getattr(self, "_bus_error", None) is not None
        ):
            raise StateError("Arm connection is unavailable")
        if self.is_moving():
            raise StateError("Cannot submit external targets during an SDK motion")
        self._require_joints_ready(indices)

    def set_joint_angles(self, angles: Mapping[int, float]) -> None:
        """Send PP/CSP positions in radians only to the named joints (J1 = 1)."""
        if not isinstance(angles, Mapping) or not angles:
            raise ValidationError(
                "angles must be a nonempty mapping of joint numbers to radians"
            )
        with self._motion_timer._lock:
            indices, values = [], []
            for joint, angle in angles.items():
                if type(joint) is not int or not 1 <= joint <= len(self._motors):
                    raise ValidationError(f"Invalid joint number {joint!r}")
                try:
                    if isinstance(angle, bool) or not math.isfinite(angle):
                        raise ValueError("non-finite angle")
                    struct.pack("<f", angle)
                except (TypeError, ValueError, OverflowError, struct.error) as error:
                    raise ValidationError(
                        f"J{joint} angle must be a finite float32 value"
                    ) from error
                indices.append(joint - 1)
                values.append(float(angle))
            self._require_direct_target(indices)
            limits = self.get_joint_limits()
            if len(limits) != len(self._motors):
                raise StateError("Joint limit count must match the joint count")
            for i, angle in zip(indices, values):
                lo, hi = limits[i]
                if not lo <= angle <= hi:
                    raise ValidationError(
                        f"J{i + 1} angle {angle} rad outside [{lo}, {hi}]"
                    )
            submit_targets(
                self._motors[i]._prepare_angle(a) for i, a in zip(indices, values)
            )

    def resume(self) -> None:
        """Reopen target admission without writing to any drive or replaying targets."""
        with self._motion_timer._lock:
            if not self._motion_timer._halted:
                return
            if self.is_moving():
                raise StateError("Motion worker is still active; wait for cleanup")
            if not self._read_feedback().is_fresh(0.5):
                raise StateError("Resume requires fresh complete feedback")
            self._require_joints_ready(position=False)
            reset = getattr(self, "_reset_stream_target", None)
            if reset is not None:
                reset()
            self._release_motion_targets(require_hold=True)

    def set_motion_queue_policy(self, *, max_target_age_s=None):
        self._can_dispatcher.set_motion_queue_policy(max_target_age_s=max_target_age_s)

    def get_motion_health(self) -> MotionQueueHealth:
        return self._can_dispatcher.get_motion_health()
