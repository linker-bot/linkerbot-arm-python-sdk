"""Measured drive enable feedback, separate from command/lifecycle caches."""

import logging
import math
import queue
import threading
import time
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass, replace
from typing import Literal

from .exceptions import (
    CANError,
    StateError,
    TimeoutError,
    ValidationError,
    _CheckedSendTimeout,
)

logger = logging.getLogger(__name__)
_MAX_AGE_S = 0.5
_ENABLE_WAIT_SLICE_S = 0.01
_active_enable = ContextVar("active_arm_enable", default=None)


class _EnableInterrupted(Exception):
    """Internal unwind for a software stop during enable."""

    may_have_sent = False


def _check_enable():
    event = _active_enable.get()
    if event is not None and event.is_set():
        raise _EnableInterrupted("Enable interrupted by software stop")


def _enable_sleep(seconds):
    event = _active_enable.get()
    if event is None:
        time.sleep(seconds)
    elif event.wait(seconds):
        _check_enable()


@contextmanager
def _enable_wait_lock(lock):
    if _active_enable.get() is None:
        with lock:
            yield
        return
    _check_enable()
    while not lock.acquire(timeout=_ENABLE_WAIT_SLICE_S):
        _check_enable()
    try:
        _check_enable()
        yield
    finally:
        lock.release()


@dataclass(frozen=True, slots=True)
class JointEnableState:
    """One drive reply. None means unknown, never an assumed enabled state.

    ``received_at`` uses the host monotonic clock. ``fault_code=None`` means
    the enable reply does not carry a fault code, not that the drive is healthy.
    """

    motor_id: int
    enabled: bool | None = None
    received_at: float | None = None
    fault_code: int | None = None
    error: str | None = None
    motion_blocked_by: str | None = None

    @property
    def motion_ready(self) -> bool:
        """Whether this sample and the SDK's position admission checks agree."""
        return (
            self.enabled is True
            and self.is_fresh()
            and not self.fault_code
            and self.motion_blocked_by is None
        )

    def is_fresh(self, max_age_s: float = _MAX_AGE_S) -> bool:
        _validate_timeout(max_age_s)
        return (
            self.enabled is not None
            and self.received_at is not None
            and 0 <= time.monotonic() - self.received_at <= max_age_s
        )


@dataclass(frozen=True, slots=True)
class ArmEnableState:
    """Per-axis measured enable feedback, ordered J1 through J7."""

    joints: tuple[JointEnableState, ...]
    connected: bool

    @property
    def state(self) -> Literal["enabled", "disabled", "partial", "unknown"]:
        """Aggregate valid feedback; expired replies produce unknown."""
        if not self.is_fresh():
            return "unknown"
        if all(joint.enabled for joint in self.joints):
            return "enabled"
        if any(joint.enabled for joint in self.joints):
            return "partial"
        return "disabled"

    def is_fresh(self, max_age_s: float = _MAX_AGE_S) -> bool:
        _validate_timeout(max_age_s)
        return (
            self.connected
            and bool(self.joints)
            and all(joint.is_fresh(max_age_s) for joint in self.joints)
        )


def _validate_timeout(timeout):
    if (
        isinstance(timeout, bool)
        or not isinstance(timeout, (int, float))
        or not math.isfinite(timeout)
        or timeout <= 0
    ):
        raise ValidationError("timeout must be a finite positive number")


class _MotorEnableFeedback:
    def _init_enable_feedback(self):
        self._enable_feedback: JointEnableState | None = None
        self._enable_pending = False
        self._enable_seen_active = False
        self._enable_receiving_lock = threading.Lock()
        self._enable_changing = False
        self._enable_since = -math.inf

    @contextmanager
    def _enable_command(self, enabled):
        _check_enable()
        with self._enable_receiving_lock:
            self._enable_changing = True
            self._enable_feedback = None
            was_pending = self._enable_pending
            if enabled:
                self._enable_pending = True
        try:
            yield
        except _EnableInterrupted as error:
            if not error.may_have_sent:
                self._enable_pending = was_pending
            raise
        else:
            if not enabled:
                self._enable_pending = False
        finally:
            with self._enable_receiving_lock:
                # Drop both old replies and replies delivered while the
                # write was queued. Arm enable reads back after the send.
                self._enable_since = time.monotonic()
                self._enable_feedback = None
                self._enable_changing = False

    def _publish_enable_feedback(self, sample):
        with self._enable_receiving_lock:
            if not self._enable_changing and sample.received_at >= self._enable_since:
                # Reject older buffered replies as well as pre-command ones.
                self._enable_since = sample.received_at
                self._enable_feedback = sample
                if sample.enabled is not None:
                    self._enable_seen_active = sample.enabled


def _warn_enable(motor, error):
    side = (
        "left"
        if 61 <= motor._id <= 67
        else "right"
        if 51 <= motor._id <= 57
        else "unknown"
    )
    joint = motor._id % 10
    logger.warning(
        "%s J%d motor %d has no confirmed enable feedback; please check "
        "(电机没有使能确认反馈，请检查): %s",
        side,
        joint,
        motor._id,
        error,
    )


def _confirm_enable(motor):
    """Only feedback failures are nonfatal; actuator sends happen outside this."""
    actual = None
    query = getattr(motor, "_query_enable_after_command", motor._query_enable_state)
    for _ in range(2):
        try:
            _check_enable()
            sample = query(0.1)
            _check_enable()
        except _CheckedSendTimeout:
            raise
        except (TimeoutError, StateError) as error:
            sample = motor._enable_feedback
            if sample is not None and sample.fault_code:
                raise StateError(
                    f"Motor {motor._id} fault 0x{sample.fault_code:02X}"
                ) from error
            actual = None
            reason = str(error)
            continue
        actual = sample.enabled
        if sample.fault_code:
            raise StateError(f"Motor {motor._id} fault 0x{sample.fault_code:02X}")
        if sample.enabled:
            motor._enabled = True
            motor._enable_pending = False
            return True
        reason = sample.error or (
            "drive reports disabled" if actual is False else "unknown drive status"
        )
    motor._enabled = actual
    if actual is False:
        motor._enable_pending = False
    _warn_enable(motor, reason)
    return False


class _ArmEnableStateMixin:
    def get_enable_state(
        self, refresh: bool = True, timeout: float = 1.0
    ) -> ArmEnableState:
        """Query actual drive status, or read cached replies without CAN I/O.

        ``timeout`` is the reply budget per joint. Failed queries return an
        unknown joint with an error. No enable/disable/mode/target writes occur.
        Closed or faulted connections return unknown without issuing requests.
        """
        if not isinstance(refresh, bool):
            raise ValidationError("refresh must be a bool")
        _validate_timeout(timeout)
        joints = []
        for i, motor in enumerate(self._motors):
            connected = not (
                getattr(self, "_closed", False)
                or getattr(self, "_closing", False)
                or getattr(self, "_bus_error", None) is not None
            )
            if not connected:
                joints.append(
                    JointEnableState(
                        motor._id,
                        error="Arm connection is unavailable",
                        motion_blocked_by="disconnected",
                    )
                )
                continue
            if refresh:
                try:
                    sample = motor._query_enable_state(timeout)
                except queue.Full:
                    sample = JointEnableState(motor._id, error="CAN send queue is full")
                except (TimeoutError, StateError, CANError) as error:
                    sample = JointEnableState(motor._id, error=str(error))
            else:
                sample = getattr(motor, "_enable_feedback", None)
                if sample is None:
                    sample = JointEnableState(motor._id, error="No enable feedback")
            reason = (
                "faulted"
                if sample.fault_code
                else "enable_unconfirmed"
                if not sample.is_fresh()
                else "disabled"
                if not sample.enabled
                else self._joint_motion_block(i)
            )
            if reason is None and self._motion_timer._halted:
                reason = "software_stopped"
            joints.append(replace(sample, motion_blocked_by=reason))
        connected = not (
            getattr(self, "_closed", False)
            or getattr(self, "_closing", False)
            or getattr(self, "_bus_error", None) is not None
        )
        return ArmEnableState(tuple(joints), connected)

    def is_software_stopped(self) -> bool:
        """Read this SDK session's motion-stop latch, without bus I/O.

        This does not report a physical emergency-stop switch or prove that a
        drive has stopped moving. enable() does not clear this latch.
        """
        return self._motion_timer._halted
