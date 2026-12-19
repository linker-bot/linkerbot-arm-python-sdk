import copy
import functools
import logging
import math
import struct
import threading
import time
import warnings
from contextvars import ContextVar
from typing import Literal

import can
import numpy as np
from linkerbot_transport import SendOutcome
from scipy.spatial.transform import Rotation as R

from linkerbot_arm._transport import arm_dispatcher, close_arm, exit_arm
from linkerbot_arm._transport.targets import (
    ArmMotionQueueMixin,
    TargetQueueMixin,
    send_checked,
    start_feedback_slots,
    stop_feedback_slots,
    submit_position_targets,
    submit_targets,
)
from linkerbot_arm.arm.a7_lite.consts import (
    CSP_LIMIT_SPD_MAX,
    CSP_LIMIT_SPD_MIN,
    MAX_ACCELERATION,
    MAX_VELOCITY,
    MIN_ACCELERATION,
    MIN_VELOCITY,
    MIT_HOLD_KD,
    MIT_HOLD_KP,
    MIT_KD_MAX,
    MIT_KD_MIN,
    MIT_KP_MAX,
    MIT_KP_MIN,
    MIT_P_MAX,
    MIT_P_MIN,
    MIT_T_MAX,
    MIT_T_MIN,
    MIT_V_MAX,
    MIT_V_MIN,
    MOVE_L_DEFAULT_ACCELERATION,
    MOVE_L_DEFAULT_ANGULAR_ACCELERATION,
    MOVE_L_DEFAULT_MAX_ANGULAR_VELOCITY,
    MOVE_L_DEFAULT_MAX_VELOCITY,
    MOVE_L_MAX_ACCELERATION,
    MOVE_L_MAX_ANGULAR_ACCELERATION,
    MOVE_L_MAX_MAX_ANGULAR_VELOCITY,
    MOVE_L_MAX_MAX_VELOCITY,
)
from linkerbot_arm.arm.common import ControlMode, Pose, State
from linkerbot_arm.arm.common._diagnostics import describe_motor
from linkerbot_arm.arm.common._discovery import check_motors
from linkerbot_arm.arm.common._joint_trajectory import plan_synchronized_joints
from linkerbot_arm.arm.common._lifecycle import disable_motors
from linkerbot_arm.arm.common._linear_trajectory import plan_bounded_linear
from linkerbot_arm.arm.common._motion import (
    joint_duration,
    point_duration,
    trapezoidal_duration,
    validate_target,
)
from linkerbot_arm.arm.common._stream import (
    plan_linear,
    stream_positions,
    stream_targets,
    wait_target_delivery,
)
from linkerbot_arm.comm import CanInterface, CANMessageDispatcher
from linkerbot_arm.enable_state import _confirm_enable, _EnableInterrupted, _warn_enable
from linkerbot_arm.exceptions import (
    StateError,
    TimeoutError,
    ValidationError,
    _CheckedSendTimeout,
    _EnableRollbackUnconfirmed,
)
from linkerbot_arm.feedback import ArmFeedback, read_feedback
from linkerbot_arm.motion_timer import CancellableHomeMixin, MotionTimer
from linkerbot_arm.periodic import PeriodicTask, scheduler_for
from linkerbot_arm.polling import PollingPlan, _validate_polling_plan
from linkerbot_arm.snapshot import _ArmSnapshotMixin

from .motor import _REPORT_OFF, A7liteMotor

logger = logging.getLogger(__name__)
_CSP_START_TOLERANCE_RAD = 0.01


class _PollingUnsupported(StateError):
    """No fresh Type2 response to repeated report-OFF requests."""


def _validate_register_angle(index: int, angle: float) -> None:
    """Reject invalid float32 targets before any joint in the batch is sent."""
    try:
        if not math.isfinite(angle):
            raise ValueError("non-finite angle")
        struct.pack("<f", angle)
    except (TypeError, ValueError, OverflowError, struct.error) as exc:
        raise ValidationError(
            f"Joint {index} angle must be a finite float32 value"
        ) from exc


def _guard_not_moving(method):
    @functools.wraps(method)
    def wrapper(self: "A7lite", *args, **kwargs):
        if self.is_moving():
            raise StateError("Cannot start new motion while arm is moving.")
        return method(self, *args, **kwargs)

    return wrapper


_point_target_arm = ContextVar("lite_point_target_arm", default=None)


def _guard_target_admission(method):
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        with self._motion_timer._lock:
            self._require_target_admission()
            return method(self, *args, **kwargs)

    return wrapper


def _guard_parameters(method):
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        with self._motion_timer._lock:
            self._require_connection()
            if (
                self.is_moving()
                and _point_target_arm.get() is not self
                and not self._motion_timer._is_worker_thread()
            ):
                raise StateError("Cannot change profiles during an SDK motion")
            return method(self, *args, **kwargs)

    return wrapper


class A7lite(ArmMotionQueueMixin, CancellableHomeMixin, _ArmSnapshotMixin):
    def __init__(
        self,
        side: Literal["left", "right"],
        interface_name: str,
        interface_type: str = "socketcan",
        tcp_offset: list[float] = [0.0, 0.0, 0.0],
        world_frame: Literal["urdf", "maestro"] = "urdf",
    ) -> None:
        if side not in ("left", "right"):
            raise ValueError(f"side must be 'left' or 'right', got {side!r}")
        if world_frame not in ("urdf", "maestro"):
            raise ValueError(
                f"world_frame must be 'urdf' or 'maestro', got {world_frame!r}"
            )
        with arm_dispatcher(
            self, "a7_lite", side, interface_name, interface_type, CANMessageDispatcher
        ) as self._can_dispatcher:
            self._motors = [
                A7liteMotor(id, self._can_dispatcher)
                for id in (range(61, 68) if side == "left" else range(51, 58))
            ]
            from linkerbot_arm.arm.kinetix import ArmKinetix

            self._kx: ArmKinetix = ArmKinetix.from_builtin(
                "a7_lite", side, tcp_offset=tcp_offset, world_frame=world_frame
            )
            # Per-joint run_mode; None means "not set yet" (enable defaults to all PP).
            self._control_modes: list[ControlMode | None] | None = None
            self._requested_control_modes: list[ControlMode] | None = None
            self._motion_timer = MotionTimer()
            self._closed: bool = False
            self._polling = False
            self._check_motors()
            for motor in self._motors:
                motor.read_initial_state()

    def start_polling(self, plan: PollingPlan) -> None:
        """Set the complete-state target rate, disabling unsolicited reports.

        A7 Lite firmware must reply to repeated report-OFF (Type24) with measured
        Type2 state. Fresh control feedback can replace a query on that axis;
        without it, poll at the configured rate. No Flash writes. Queued
        batches do not accumulate and missed ticks are not sent in a burst.
        """
        _validate_polling_plan(plan, model="A7 Lite")
        # Type2 always contains both joint state and temperature.
        frequency_hz = max(plan.joint_state_hz, plan.temperature_hz)
        with self._motion_timer._lock:
            self._require_connection()
            self.stop_polling()
            if not frequency_hz:
                return
            dispatcher = self._can_dispatcher
            interval_s = 1.0 / frequency_hz
            queries = tuple(
                can.Message(
                    arbitration_id=(24 << 24) | (0xFD << 8) | motor._id,
                    is_extended_id=True,
                    data=_REPORT_OFF,
                )
                for motor in self._motors
            )

            next_health_check = 0.0
            missing = set()
            slots = None

            def query(_notify, indices=range(len(queries)), deadline=None):
                nonlocal next_health_check, missing
                now = time.monotonic()
                if now >= next_health_check:
                    stale = {
                        motor._id
                        for motor in self._motors
                        if now - (motor._type2_sample[1] or 0.0) > 0.5
                    }
                    for mid in sorted(stale - missing):
                        logger.error("Lite motor %d lost Type2 feedback", mid)
                    missing = stale
                    next_health_check = now + 0.1

                frames = []
                queried = []
                for i in indices:
                    motor, message = self._motors[i], queries[i]
                    seq, received = motor._type2_sample
                    new_samples = seq - last_seen[i]
                    last_seen[i] = seq
                    owed = pending_replies[i]
                    pending_replies[i] = max(0, owed - new_samples)
                    # Query and control replies carry identical Type2 IDs. Reserve
                    # the replies which pending queries could account for before
                    # using one extra sample to credit a real control send.
                    if (
                        new_samples > owed
                        and received is not None
                        and 0 <= now - received < interval_s
                        and (slots is None or not slots.scheduled(motor))
                        and (target := getattr(motor, "_target_receipt", None))
                        is not None
                        and target is not credited_targets[i]
                        and target.outcome is SendOutcome.DISPATCHED
                        and (claimed := target.claimed_at_s) is not None
                        and claimed <= received
                    ):
                        credited_targets[i] = target
                        continue
                    frames.append(message)
                    queried.append(i)
                if not frames:
                    return None
                receipt = dispatcher._submit_target_frames(
                    frames, deadline_at_s=deadline
                )
                for i in queried:
                    # Allow one late query reply without building up permanent
                    # debt if an axis stops replying or the transport drops frames.
                    pending_replies[i] = min(2, pending_replies[i] + 1)
                return receipt

            # Configure report-OFF first, then verify a second request
            # after the old report pipeline has had time to drain.
            # Type2 has no transaction ID, so don't accept the first
            # transition frame as evidence for repeated requests.
            for message in queries:
                send_checked(dispatcher, message)
            time.sleep(0.015)
            before = [motor._type2_sample[0] for motor in self._motors]
            time.sleep(0.025)
            for motor, previous in zip(self._motors, before):
                if motor._type2_sample[0] != previous:
                    raise _PollingUnsupported(
                        f"Motor {motor._id} continued unsolicited reporting"
                    )
            for motor, message in zip(self._motors, queries):
                previous = motor._type2_sample[0]
                send_checked(dispatcher, message)
                deadline = time.monotonic() + 0.1
                while motor._type2_sample[0] == previous:
                    if time.monotonic() >= deadline:
                        raise _PollingUnsupported(
                            f"Motor {motor._id} did not acknowledge repeated report-OFF"
                        )
                    time.sleep(0.001)
            last_seen = [motor._type2_sample[0] for motor in self._motors]
            pending_replies = [0] * len(queries)
            credited_targets = [None] * len(queries)
            if plan.joint_state_hz:
                slots = start_feedback_slots(dispatcher, interval_s, self._motors)
            try:
                if slots is None:
                    tasks = [PeriodicTask(interval_s, query)]
                else:
                    tasks = [
                        slots.query_task(
                            motor,
                            lambda notify, deadline, i=i: query(notify, (i,), deadline),
                        )
                        for i, motor in enumerate(self._motors)
                    ]
                scheduler_for(dispatcher).replace(self, tasks)
            except BaseException:
                if slots is not None:
                    slots.close()
                raise
            self._polling = True

    def stop_polling(self) -> None:
        """Stop explicit polling; leave unsolicited reports disabled."""
        with self._motion_timer._lock:
            if not getattr(self, "_polling", False):
                return
            stop_feedback_slots(self._can_dispatcher)
            scheduler_for(self._can_dispatcher).remove(self)
            self._polling = False

    @property
    def control_modes(self) -> list[ControlMode | None] | None:
        """Confirmed modes; an individual ``None`` means the mode is unknown."""
        if self._control_modes is None:
            return None
        return list(self._control_modes)

    def _all_modes_are(self, mode: ControlMode) -> bool:
        modes = self._control_modes
        return modes is not None and all(m == mode for m in modes)

    def _any_mode_is(self, mode: ControlMode) -> bool:
        modes = self._control_modes
        return modes is not None and any(m == mode for m in modes)

    def _wait_reporting_data(self, timeout_s: float = 1.0) -> None:
        """Wait for all motors to receive reporting data.

        Polls until every motor has received at least one reporting
        frame (angle, velocity, torque, temperature), or raises
        StateError on timeout.
        """
        deadline = time.perf_counter() + timeout_s
        while time.perf_counter() < deadline:
            if all(motor.has_reporting_data() for motor in self._motors):
                return
            time.sleep(0.01)

        missing = [
            describe_motor(m._id) for m in self._motors if not m.has_reporting_data()
        ]
        raise StateError(
            f"{', '.join(missing)} did not report data within {timeout_s}s. "
            f"Check that reporting is enabled and CAN bus is healthy."
        )

    def _check_motors(self) -> None:
        check_motors(self._motors)

    def _on_bus_error(self, error: Exception) -> None:
        self._bus_error = error
        self._closed = True

    @property
    def can_interface(self) -> CanInterface:
        """CAN interface this arm is bound to."""
        return self._can_dispatcher.can_interface

    def is_moving(self) -> bool:
        return self._motion_timer.is_moving()

    def wait_motion_done(self) -> None:
        self._motion_timer.wait_done()
        if self._all_modes_are(ControlMode.CSP):
            self._motion_timer._wait_worker_done(report_error=True)

    def set_control_mode(self, mode: ControlMode) -> None:
        """Set all joints to the same mode; disable explicitly to change modes."""
        self.set_control_modes([mode] * len(self._motors))

    def set_control_modes(self, modes: list[ControlMode]) -> None:
        """Set PP/MIT/CSP per joint. Matching modes need no write or stop."""
        n = len(self._motors)
        if len(modes) != n:
            raise ValueError(f"modes count must be {n}, got {len(modes)}")
        for i, mode in enumerate(modes):
            if mode not in (ControlMode.PP, ControlMode.MIT, ControlMode.CSP):
                raise ValidationError(
                    "A7lite only supports ControlMode.PP, ControlMode.MIT, "
                    f"and ControlMode.CSP, got joint {i}={mode!r}"
                )
        with self._motion_timer._lock:
            self._require_connection()
            self._configure_modes(modes)

    def _read_drive_states(self) -> list[tuple[bool, int]]:
        return [motor._query_drive_state() for motor in self._motors]

    def _read_axis_run_mode(self, i, *, allow_timeout=False):
        motor = self._motors[i]
        if self._control_modes is None:
            self._control_modes = [None] * len(self._motors)
        try:
            raw = motor._read_run_mode()
        except TimeoutError as error:
            self._control_modes[i] = None
            if not allow_timeout:
                raise
            _warn_enable(motor, error)
            return None
        except StateError:
            self._control_modes[i] = None
            raise
        self._control_modes[i] = next(
            (
                mode
                for mode, value in A7liteMotor._CONTROL_MODE_MAP.items()
                if raw == value
            ),
            None,
        )
        return raw

    def _write_axis_mode(self, i, mode, *, allow_timeout=False):
        self._control_modes[i] = None
        motor = self._motors[i]
        motor.set_control_mode(mode)
        raw = self._read_axis_run_mode(i, allow_timeout=allow_timeout)
        if raw is not None and self._control_modes[i] != mode:
            raise StateError(f"Motor {motor._id} did not confirm run_mode {mode.name}")
        return raw is not None

    def _configure_modes(self, modes):
        changes = []
        for i, mode in enumerate(modes):
            self._read_axis_run_mode(i)
            if self._control_modes[i] != mode:
                changes.append((i, mode))
        if changes:
            states = self._read_drive_states()
            if self.is_moving() or any(enabled for enabled, _ in states):
                raise StateError("Disable A7 Lite before changing control modes")
            for i, mode in changes:
                self._write_axis_mode(i, mode)
        self._requested_control_modes = list(modes)

    def enable(self) -> None:
        """Enable drives; missing confirmation warns and leaves other axes active."""
        self._enable_checked()

    def _enable_checked(self) -> bool:
        with self._enable_scope():
            self._require_connection()
            if getattr(self, "_enable_rollback_pending", False):
                raise _EnableRollbackUnconfirmed(
                    "A7 Lite enable rollback is unconfirmed; call disable before enabling"
                )
            states = []
            for motor in self._motors:
                try:
                    state = motor._query_drive_state()
                    motor._enabled = state[0]
                    motor._enable_pending = False
                    states.append(state)
                except _CheckedSendTimeout:
                    raise
                except (TimeoutError, StateError):
                    motor._enabled = None
                    sample = motor._enable_feedback
                    states.append(
                        (None, sample.fault_code if sample is not None else 0)
                    )
            for motor, (_, fault) in zip(self._motors, states):
                if fault:
                    raise StateError(
                        f"Motor {motor._id} fault 0x{fault:02X}; disable and reset_error before enabling"
                    )
            if all(enabled is True for enabled, _ in states):
                for i, motor in enumerate(self._motors):
                    raw = self._read_axis_run_mode(i, allow_timeout=True)
                    if raw is not None and self._control_modes[i] is None:
                        raise StateError(
                            f"Motor {motor._id} reports unsupported run_mode {raw}"
                        )
                self._require_connection()
                if all(mode is not None for mode in self._control_modes):
                    self._requested_control_modes = list(self._control_modes)
                return False
            if self.is_moving():
                raise StateError("Cannot enable while a motion is still active")
            self._motion_timer.cancel()
            modes = getattr(self, "_requested_control_modes", None) or [
                self._joint_mode(i) or ControlMode.PP for i in range(len(self._motors))
            ]
            ready = set()
            changes = []
            for i, (motor, mode, (enabled, _)) in enumerate(
                zip(self._motors, modes, states)
            ):
                raw = self._read_axis_run_mode(i, allow_timeout=True)
                if raw is None:
                    continue
                if raw != A7liteMotor._CONTROL_MODE_MAP[mode]:
                    if enabled is not False:
                        raise StateError(
                            f"Motor {motor._id}: disable before changing control modes"
                        )
                    changes.append((i, mode))
                else:
                    ready.add(i)
            for i, mode in changes:
                if self._write_axis_mode(i, mode, allow_timeout=True):
                    ready.add(i)
            self._requested_control_modes = list(modes)
            if self._motion_timer._halted or self._has_cancelled_motion_target():
                # When reenabling after disable, seed the drives from measured
                # position so an unfinished pre-stop command cannot take over.
                ready = set(self._seed_enable_positions(sorted(ready)))
            attempted = []
            try:
                for i, (motor, (enabled, _)) in enumerate(zip(self._motors, states)):
                    if i not in ready or enabled is True:
                        continue
                    attempted.append(motor)
                    motor.enable()
                    _confirm_enable(motor)
                self._require_connection()
            except _EnableInterrupted:
                raise
            except BaseException as error:
                failures = []
                for motor in attempted:
                    try:
                        motor.disable()
                        motor._confirm_drive_state(False)
                    except BaseException as failure:
                        failures.append(f"motor {motor._id}: {failure}")
                        logger.error(
                            "A7 Lite enable rollback failed for %s", failures[-1]
                        )
                if failures:
                    self._enable_rollback_pending = True
                    self._pause_motion_targets()
                if failures and isinstance(error, Exception):
                    raise _EnableRollbackUnconfirmed(
                        f"A7 Lite enable failed: {error}; rollback unconfirmed: "
                        + "; ".join(failures)
                    ) from error
                raise
            return True

    def disable(self) -> None:
        with self._motion_timer._lock:
            was_halted = getattr(self._motion_timer, "_halted", False)
            self._pause_motion_targets()
            disable_motors(self._motors)
            if getattr(self, "_enable_rollback_pending", False):
                for motor in self._motors:
                    motor._confirm_drive_state(False)
                self._enable_rollback_pending = False
            if not was_halted:
                self._release_motion_targets()

    # def get_error(self) -> A7liteError: ...

    def reset_error(self) -> None:
        """Clear faults only when all drives are stopped (A7 Lite Type4 is a stop)."""
        with self._motion_timer._lock:
            self._require_connection()
            states = self._read_drive_states()
            if self.is_moving() or any(enabled for enabled, _ in states):
                raise StateError(
                    "Disable A7 Lite before reset_error; Type4 also stops the drive"
                )
            for motor in self._motors:
                motor.reset_error()
                motor._confirm_drive_state(False, fault_free=True)

    def emergency_stop(self) -> None:
        """Cancel motion and request a hold without changing drive parameters."""
        with self._software_stop():
            self._hold_possible_joints(
                lambda i, motor, mode: self._hold_joint(motor, mode)
            )

    @staticmethod
    def _hold_position(motor):
        if isinstance(motor._dispatcher, TargetQueueMixin):
            return ArmMotionQueueMixin._fresh_hold_angle(motor)
        try:
            position = motor.angle.angle
        except AttributeError as error:
            raise StateError(
                "Position feedback is unavailable for a stop hold"
            ) from error
        _validate_register_angle(motor._id, position)
        return position

    def _hold_joint(self, motor, mode):
        if mode == ControlMode.MIT:
            submit_targets(
                (self._prepare_mit_hold(motor, self._hold_position(motor)),),
                enforce_age=False,
            )
        else:
            # Motor-level holds bypass ordinary soft limits and target-age
            # admission; a measured position outside a configured limit must
            # not cause an intended stop to be rejected.
            motor.set_angle(self._hold_position(motor))

    def _prepare_position_hold(self, i, motor):
        position = self._hold_position(motor)
        if self._joint_mode(i) == ControlMode.MIT:
            return self._prepare_mit_hold(motor, position)
        return motor._prepare_angle(position)

    def _prepare_mit_hold(self, motor: A7liteMotor, position):
        """Prepare a Type1 MIT hold at the measured position."""
        kp = max(motor.mit_kp or 0.0, MIT_HOLD_KP)
        kd = max(motor.mit_kd or 0.0, MIT_HOLD_KD)
        return motor._prepare_mit(position, 0.0, kp, kd, 0.0)

    def _require_target_admission(self):
        self._require_connection()
        self._motion_timer._require_admission()
        if self.is_moving() and not self._motion_timer._is_worker_thread():
            raise StateError("Cannot submit external targets during an SDK motion")

    def _require_connection(self):
        if getattr(self, "_closed", False) or (
            getattr(self, "_closing", False)
            and not self._motion_timer._is_worker_thread()
        ):
            raise StateError("A7lite connection is closed or closing")

    def _require_motion_admission(self):
        self._require_connection()
        self._motion_timer._require_admission()

    def _admit_point_target(self, target, *, check_limits=True):
        previous = _point_target_arm.set(self)
        try:
            self._set_angles(target, check_limits=check_limits)
        finally:
            _point_target_arm.reset(previous)

    def set_angles(self, angles: list[float]) -> None:
        """Stream a seven-joint PP/CSP target; replace any unstarted target."""
        with self._motion_timer._lock:
            self._require_direct_target()
            validate_target(self, angles)
            submit_position_targets(
                motor._prepare_angle(angle)
                for motor, angle in zip(self._motors, angles)
            )

    @_guard_target_admission
    def _set_angles(self, angles: list[float], *, check_limits: bool = True) -> None:
        if self._motion_timer._is_worker_thread() or _point_target_arm.get() is self:
            self._require_joints_ready()
        validate_target(self, angles, check_limits=check_limits)
        submit_targets(
            (motor._prepare_angle(angle) for motor, angle in zip(self._motors, angles)),
            use_feedback_slot=_point_target_arm.get() is not self,
        )

    def _validate_mit_joint(
        self,
        i: int,
        p: float,
        v: float,
        kp: float,
        kd: float,
        t: float,
    ) -> None:
        if not (MIT_P_MIN <= p <= MIT_P_MAX):
            raise ValidationError(
                f"Joint {i} MIT position {p} out of range [{MIT_P_MIN}, {MIT_P_MAX}]"
            )
        if not (MIT_V_MIN <= v <= MIT_V_MAX):
            raise ValidationError(
                f"Joint {i} MIT velocity {v} out of range [{MIT_V_MIN}, {MIT_V_MAX}]"
            )
        if not (MIT_KP_MIN <= kp <= MIT_KP_MAX):
            raise ValidationError(
                f"Joint {i} MIT kp {kp} out of range [{MIT_KP_MIN}, {MIT_KP_MAX}]"
            )
        if not (MIT_KD_MIN <= kd <= MIT_KD_MAX):
            raise ValidationError(
                f"Joint {i} MIT kd {kd} out of range [{MIT_KD_MIN}, {MIT_KD_MAX}]"
            )
        if not (MIT_T_MIN <= t <= MIT_T_MAX):
            raise ValidationError(
                f"Joint {i} MIT torque {t} out of range [{MIT_T_MIN}, {MIT_T_MAX}]"
            )

    @_guard_target_admission
    def set_mits(
        self,
        positions: list[float],
        *,
        kps: list[float],
        kds: list[float],
        velocities: list[float] | None = None,
        torques: list[float] | None = None,
        check_limits: bool = True,
    ) -> None:
        """Stream one MIT / 运控 command to all 7 joints (A7 Lite extended-frame type 1).

        Must be called after ``set_control_mode(ControlMode.MIT)`` and
        ``enable()``. Host should call this periodically (typically
        ≥100 Hz); do not rely on PP ``move_j`` / ``set_angles``.

        For mixed PP/MIT/CSP arms, use :meth:`stream_joint_targets` instead.

        Args:
            positions: Desired joint angles (rad), length 7.
            kps: Position gains, each in ``[0, 500]``.
            kds: Velocity gains, each in ``[0, 5]``.
            velocities: Desired joint velocities (rad/s); default all zeros.
            torques: Feed-forward torques (N·m); default all zeros.
            check_limits: If True, enforce URDF joint soft limits on
                ``positions``.

        Raises:
            StateError: If control mode is not MIT on every joint.
            ValidationError: If lengths or value ranges are invalid.
        """
        if not self._all_modes_are(ControlMode.MIT):
            raise StateError(
                "set_mits() requires all joints in ControlMode.MIT; "
                "call set_control_mode(ControlMode.MIT) then enable(), "
                "or use stream_joint_targets() for mixed modes"
            )
        self._require_joints_ready(position=False)
        n = len(self._motors)
        if velocities is None:
            velocities = [0.0] * n
        if torques is None:
            torques = [0.0] * n
        for name, values in (
            ("positions", positions),
            ("velocities", velocities),
            ("kps", kps),
            ("kds", kds),
            ("torques", torques),
        ):
            if len(values) != n:
                raise ValueError(f"{name} count must be {n}, got {len(values)}")

        if check_limits:
            limits = self._kx.get_joint_limits()
            if len(limits) != n:
                raise StateError("Joint limit count must match the joint count")
            for i, (angle, (lo, hi)) in enumerate(zip(positions, limits)):
                if not (lo <= angle <= hi):
                    raise ValidationError(
                        f"Joint {i} angle {angle:.4f} rad out of range "
                        f"[{lo:.4f}, {hi:.4f}]"
                    )

        for i, (p, v, kp, kd, t) in enumerate(
            zip(positions, velocities, kps, kds, torques)
        ):
            self._validate_mit_joint(i, p, v, kp, kd, t)

        submit_targets(
            motor._prepare_mit(p, v, kp, kd, t)
            for motor, p, v, kp, kd, t in zip(
                self._motors, positions, velocities, kps, kds, torques
            )
        )

    @_guard_target_admission
    def stream_joint_targets(
        self,
        positions: list[float],
        *,
        kps: list[float] | None = None,
        kds: list[float] | None = None,
        velocities: list[float] | None = None,
        torques: list[float] | None = None,
        check_limits: bool = True,
    ) -> None:
        """Stream one cycle of targets with per-joint PP/MIT/CSP dispatch.

        - ``MIT`` joints: A7 Lite Type1 ``set_mit(p, v, kp, kd, t_ff)``
        - ``PP`` / ``CSP`` joints: register ``loc_ref`` via ``set_angle``

        Must be called after :meth:`set_control_modes` / :meth:`set_control_mode`
        and :meth:`enable`. Host should call this periodically (≥100 Hz) when
        any joint is in MIT or CSP.
        """
        n = len(self._motors)
        modes = self._control_modes
        if modes is None:
            raise StateError(
                "stream_joint_targets() requires set_control_modes() / "
                "set_control_mode() before enable()"
            )
        self._require_joints_ready(position=False)
        if kps is None:
            kps = [0.0] * n
        if kds is None:
            kds = [0.0] * n
        if velocities is None:
            velocities = [0.0] * n
        if torques is None:
            torques = [0.0] * n
        for name, values in (
            ("positions", positions),
            ("velocities", velocities),
            ("kps", kps),
            ("kds", kds),
            ("torques", torques),
        ):
            if len(values) != n:
                raise ValueError(f"{name} count must be {n}, got {len(values)}")

        if check_limits:
            limits = self._kx.get_joint_limits()
            if len(limits) != n:
                raise StateError("Joint limit count must match the joint count")
            for i, (angle, (lo, hi)) in enumerate(zip(positions, limits)):
                if not (lo <= angle <= hi):
                    raise ValidationError(
                        f"Joint {i} angle {angle:.4f} rad out of range "
                        f"[{lo:.4f}, {hi:.4f}]"
                    )

        for i, (mode, p, v, kp, kd, t) in enumerate(
            zip(modes, positions, velocities, kps, kds, torques)
        ):
            if mode == ControlMode.MIT:
                self._validate_mit_joint(i, p, v, kp, kd, t)
            else:
                _validate_register_angle(i, p)

        submit_targets(
            (
                motor._prepare_mit(p, v, kp, kd, t)
                if mode == ControlMode.MIT
                else motor._prepare_angle(p)
                for motor, mode, p, v, kp, kd, t in zip(
                    self._motors, modes, positions, velocities, kps, kds, torques
                )
            ),
            use_feedback_slot=True,
        )

    @_guard_target_admission
    def set_csp_angles(
        self,
        angles: list[float],
        *,
        check_limits: bool = True,
    ) -> None:
        """Stream CSP position targets to all 7 joints (``loc_ref`` / ``0x7016``).

        Must be called after ``set_control_mode(ControlMode.CSP)`` and
        ``enable()``. Host should call this periodically (typically
        ≥100 Hz). Set velocity cap first with :meth:`set_limit_spds`.

        Args:
            angles: Desired joint angles (rad), length 7.
            check_limits: If True, enforce URDF joint soft limits.

        Raises:
            StateError: If control mode is not CSP on every joint.
            ValidationError: If lengths or angles are invalid.
        """
        if not self._all_modes_are(ControlMode.CSP):
            raise StateError(
                "set_csp_angles() requires all joints in ControlMode.CSP; "
                "call set_control_mode(ControlMode.CSP) then enable(), "
                "or use stream_joint_targets() for mixed modes"
            )
        self._require_joints_ready()
        self._set_angles(angles, check_limits=check_limits)

    @_guard_parameters
    def set_limit_spds(self, limit_spds: list[float]) -> None:
        """Set CSP velocity limits (``0x7017``) for all joints, rad/s."""
        if len(limit_spds) != len(self._motors):
            raise ValueError(f"limit_spds count must be 7, got {len(limit_spds)}")
        for i, spd in enumerate(limit_spds):
            if not (CSP_LIMIT_SPD_MIN <= spd <= CSP_LIMIT_SPD_MAX):
                raise ValidationError(
                    f"Joint {i} CSP limit_spd {spd} out of range "
                    f"[{CSP_LIMIT_SPD_MIN}, {CSP_LIMIT_SPD_MAX}]"
                )
        for motor, spd in zip(self._motors, limit_spds):
            motor.set_limit_spd(spd)

    def get_limit_spds(self) -> list[float]:
        """Return cached CSP velocity limits (rad/s) for all joints."""
        return [motor.limit_spd for motor in self._motors]

    @_guard_parameters
    def set_velocities(self, velocities: list[float]) -> None:
        if len(velocities) != len(self._motors):
            raise ValueError(f"Velocities count must be 7, got {len(velocities)}")
        for i, v in enumerate(velocities):
            if not (MIN_VELOCITY <= v <= MAX_VELOCITY):
                raise ValidationError(
                    f"Joint {i} velocity {v} out of range [{MIN_VELOCITY}, {MAX_VELOCITY}]"
                )
        for motor, velocity in zip(self._motors, velocities):
            motor.set_velocity(velocity)

    @_guard_parameters
    def set_accelerations(self, accelerations: list[float]) -> None:
        if len(accelerations) != len(self._motors):
            raise ValueError(f"Accelerations count must be 7, got {len(accelerations)}")
        for i, a in enumerate(accelerations):
            if not (MIN_ACCELERATION <= a <= MAX_ACCELERATION):
                raise ValidationError(
                    f"Joint {i} acceleration {a} out of range [{MIN_ACCELERATION}, {MAX_ACCELERATION}]"
                )
        for motor, acceleration in zip(self._motors, accelerations):
            motor.set_acceleration(acceleration)

    def _read_feedback(self) -> ArmFeedback:
        """Read cached measured joints with monotonic reception times, without I/O."""
        return read_feedback(self)

    def get_state(self) -> State:
        return State(
            pose=self.get_pose(),
            joint_angles=[motor.angle for motor in self._motors],
            joint_control_angles=[motor.control_angle for motor in self._motors],
            joint_velocities=[motor.velocity for motor in self._motors],
            joint_control_velocities=[motor.control_velocity for motor in self._motors],
            joint_control_acceleration=[
                motor.control_acceleration for motor in self._motors
            ],
            joint_torques=[motor.torque for motor in self._motors],
            joint_temperatures=[motor.temperature for motor in self._motors],
        )

    def get_angles(self) -> list[float]:
        return [motor.angle.angle for motor in self._motors]

    def get_control_angles(self) -> list[float]:
        return [motor.control_angle.angle for motor in self._motors]

    def get_velocities(self) -> list[float]:
        return [motor.velocity.velocity for motor in self._motors]

    def get_control_velocities(self) -> list[float]:
        return [motor.control_velocity.velocity for motor in self._motors]

    def get_control_acceleration(self) -> list[float]:
        return [motor.control_acceleration.acceleration for motor in self._motors]

    def get_torques(self) -> list[float]:
        return [motor.torque.torque for motor in self._motors]

    def get_temperatures(self) -> list[float]:
        return [motor.temperature.temperature for motor in self._motors]

    def get_pose(self) -> Pose:
        return self._kx.forward_kinematics(self.get_angles())

    def home(self, *, blocking: bool = True) -> None:
        """Move all joints to zero; a stopped arm must be resumed first."""
        self.move_j([0.0] * len(self._motors), blocking=blocking)

    def _require_csp_motion(self, *, recovering=False):
        self._require_connection()
        if not self._all_modes_are(ControlMode.CSP):
            raise StateError("CSP planning requires all seven joints in CSP mode")
        if recovering:
            if not getattr(self, "_recovering_home", False):
                raise StateError("CSP home recovery was cancelled")
        else:
            self._require_motion_admission()
        self._require_joints_ready()

    def _csp_start_angles(self, expected=None):
        feedback = self._read_feedback()
        if not feedback.is_fresh(0.5):
            raise StateError("CSP planning requires fresh complete joint feedback")
        angles = [joint.angle for joint in feedback.joints]
        validate_target(self, angles)
        if expected is not None:
            if any(
                abs(a - b) > _CSP_START_TOLERANCE_RAD for a, b in zip(angles, expected)
            ):
                raise StateError("CSP path start does not match measured joints")
            self._require_joints_ready()
        return angles

    def _csp_profiles(self):
        try:
            speeds = self.get_limit_spds()
            ramps = self.get_control_acceleration()
        except AttributeError as error:
            raise StateError(
                "CSP speed or acceleration limit is unavailable"
            ) from error
        for values, maximum, name in (
            (speeds, CSP_LIMIT_SPD_MAX, "set_limit_spds()"),
            (ramps, MAX_ACCELERATION, "set_accelerations()"),
        ):
            if len(values) != len(self._motors) or any(
                not math.isfinite(value) or not 0 < value <= maximum for value in values
            ):
                raise StateError(f"CSP planning requires positive limits from {name}")
        return speeds, ramps, ramps

    def _require_legacy_motion(self):
        self._require_motion_admission()
        if self._any_mode_is(ControlMode.CSP):
            raise StateError(
                "Planned motion requires all joints in CSP or the legacy PP path; "
                "use stream_joint_targets() for mixed modes"
            )
        self._require_joints_ready()

    def _run_csp_point(self, plan, *, blocking):
        recovering = (
            getattr(self, "_recovering_home", False)
            and getattr(self, "_recovery_owner", None) == threading.get_ident()
        )
        timer = self._motion_timer

        def guard():
            self._require_csp_motion(recovering=recovering)
            if recovering:
                self._home_admitted = True

        def execute():
            try:
                if not wait_target_delivery(self):
                    return
                start = self._csp_start_angles()
                profiles = self._csp_profiles()
                target = plan(start)
                validate_target(self, target)
                points = plan_synchronized_joints(
                    start, target, profiles, cancelled=lambda: timer._wait_cancelled(0)
                )
                stream_positions(
                    self,
                    points,
                    check_limits=False,
                    joint_profile=(start, *profiles),
                    wait_for_delivery=True,
                    before_first_target=lambda: self._csp_start_angles(expected=start),
                )
            except BaseException:
                if recovering:
                    try:
                        self.emergency_stop()
                    except BaseException:
                        logger.exception("CSP home recovery cleanup also failed")
                raise

        timer._run_stream(execute, blocking=blocking, guard=guard)

    @_guard_not_moving
    def move_j(
        self,
        target_joints: list[float],
        *,
        blocking: bool = True,
    ) -> None:
        """Move to target joint angles using PP or a synchronized CSP path.

        PP sends one target per motor and estimates the duration. With all
        joints in CSP, the SDK plans and streams the position waypoints.

        Args:
            target_joints: Target angles (rad) for all 7 joints.
            blocking: If True, block until motion completes.
        """
        validate_target(self, target_joints)
        if self._all_modes_are(ControlMode.CSP):
            target = list(target_joints)
            self._run_csp_point(lambda _: target, blocking=blocking)
            return
        self._motion_timer._plan_and_start(
            lambda: target_joints,
            lambda target: point_duration(self, target),
            lambda target: self._admit_point_target(target),
            guard=self._require_legacy_motion,
        )
        if blocking:
            self.wait_motion_done()

    @_guard_not_moving
    def move_p(
        self,
        target_pose: Pose,
        *,
        current_angles: list[float] | None = None,
        blocking: bool = True,
    ) -> None:
        """Move to target pose (point-to-point).

        Solves IK for the target pose, then delegates to move_j.
        The end-effector path is NOT guaranteed to be a straight line.

        Args:
            target_pose: Desired end-effector pose (position in m, orientation in rad).
            current_angles: Current joint angles (rad) for IK seeding;
                read from motors if None.
            blocking: If True, block until motion completes.
        """

        if self._all_modes_are(ControlMode.CSP):
            pose = copy.deepcopy(target_pose)
            seed = None if current_angles is None else list(current_angles)
            self._run_csp_point(
                lambda start: self.inverse_kinematics(
                    pose, current_angles=start if seed is None else seed
                ),
                blocking=blocking,
            )
            return

        def plan():
            angles = self.get_angles() if current_angles is None else current_angles
            target = self.inverse_kinematics(target_pose, current_angles=angles)
            validate_target(self, target)
            return target

        self._motion_timer._plan_and_start(
            plan,
            lambda target: point_duration(self, target),
            lambda target: self._admit_point_target(target, check_limits=False),
            guard=self._require_legacy_motion,
        )
        if blocking:
            self.wait_motion_done()

    @_guard_not_moving
    def move_l(
        self,
        target_pose: Pose,
        *,
        max_velocity: float = MOVE_L_DEFAULT_MAX_VELOCITY,
        max_angular_velocity: float = MOVE_L_DEFAULT_MAX_ANGULAR_VELOCITY,
        acceleration: float = MOVE_L_DEFAULT_ACCELERATION,
        angular_acceleration: float = MOVE_L_DEFAULT_ANGULAR_ACCELERATION,
        current_pose: Pose | None = None,
        current_angles: list[float] | None = None,
    ) -> None:
        """Move the end-effector along a straight line in Cartesian space.

        ArmKinetix.plan_move_l completes and validates the entire plan before
        streaming. Submissions are separated by at least 10 ms; scheduling or
        send delays stretch the trajectory instead of triggering catch-up.
        PP temporarily raises and restores the drive's profile limits.
        CSP checks the full line against host joint limits and writes no PP
        registers. Completion is not a measurement of physical arrival.

        Args:
            target_pose: Desired end-effector pose (position in m, orientation in rad).
            max_velocity: Peak translational velocity (m/s).
            max_angular_velocity: Peak angular velocity (rad/s).
            acceleration: Translational acceleration (m/s^2).
            angular_acceleration: Angular acceleration (rad/s^2).
            current_pose: Starting pose (position in m, orientation in rad);
                read from motors if None.
            current_angles: Starting joint angles (rad); read from motors if None.
        """
        if not (0 < max_velocity <= MOVE_L_MAX_MAX_VELOCITY):
            raise ValidationError(
                f"max_velocity {max_velocity} out of range (0, {MOVE_L_MAX_MAX_VELOCITY}]"
            )
        if not (0 < max_angular_velocity <= MOVE_L_MAX_MAX_ANGULAR_VELOCITY):
            raise ValidationError(
                f"max_angular_velocity {max_angular_velocity} out of range (0, {MOVE_L_MAX_MAX_ANGULAR_VELOCITY}]"
            )
        if not (0 < acceleration <= MOVE_L_MAX_ACCELERATION):
            raise ValidationError(
                f"acceleration {acceleration} out of range (0, {MOVE_L_MAX_ACCELERATION}]"
            )
        if not (0 < angular_acceleration <= MOVE_L_MAX_ANGULAR_ACCELERATION):
            raise ValidationError(
                f"angular_acceleration {angular_acceleration} out of range (0, {MOVE_L_MAX_ANGULAR_ACCELERATION}]"
            )

        csp = self._all_modes_are(ControlMode.CSP)
        with self._motion_timer._stream_scope(
            guard=self._require_csp_motion if csp else self._require_legacy_motion
        ) as active:
            if not active:
                return
            if csp:
                if current_pose is not None and current_angles is None:
                    raise ValueError(
                        "current_angles must be provided when current_pose is specified."
                    )
                if not wait_target_delivery(self):
                    return
                measured = self._csp_start_angles()
                if current_angles is not None:
                    validate_target(self, current_angles)
                    if any(
                        abs(a - b) > _CSP_START_TOLERANCE_RAD
                        for a, b in zip(measured, current_angles)
                    ):
                        raise StateError(
                            "CSP MoveL start does not match measured joints"
                        )
                current_angles = measured
                current_pose = self._kx.forward_kinematics(measured)
                profiles = self._csp_profiles()
                waypoints, _ = plan_bounded_linear(
                    self,
                    current_pose,
                    current_angles,
                    target_pose,
                    profiles=profiles,
                    max_velocity=max_velocity,
                    acceleration=acceleration,
                    max_angular_velocity=max_angular_velocity,
                    angular_acceleration=angular_acceleration,
                )
                if waypoints:
                    stream_positions(
                        self,
                        waypoints,
                        check_limits=False,
                        joint_profile=(measured, *profiles),
                        wait_for_delivery=True,
                        before_first_target=lambda: self._csp_start_angles(
                            expected=measured
                        ),
                    )
                return
            if current_angles is not None and current_pose is not None:
                fk_pose = self._kx.forward_kinematics(current_angles)
                if not self._poses_close(fk_pose, current_pose):
                    warnings.warn(
                        "current_pose does not match FK(current_angles). "
                        "Using FK result instead.",
                        stacklevel=2,
                    )
                    current_pose = fk_pose
            elif current_angles is not None:
                current_pose = self._kx.forward_kinematics(current_angles)
            elif current_pose is not None:
                raise ValueError(
                    "current_angles must be provided when current_pose is specified."
                )
            else:
                current_angles = self.get_angles()
                current_pose = self._kx.forward_kinematics(current_angles)

            waypoints = plan_linear(
                self,
                current_pose,
                current_angles,
                target_pose,
                max_velocity=max_velocity,
                acceleration=acceleration,
                max_angular_velocity=max_angular_velocity,
                angular_acceleration=angular_acceleration,
            )
            if waypoints:
                stream_targets(
                    self,
                    waypoints,
                    max_velocity=MAX_VELOCITY,
                    max_acceleration=MAX_ACCELERATION,
                )

    @staticmethod
    def _poses_close(
        a: Pose, b: Pose, pos_tol: float = 1e-3, rot_tol: float = 1e-2
    ) -> bool:
        """Check whether two poses are approximately equal.

        Args:
            a, b: Poses to compare.
            pos_tol: Position tolerance in meters (default 1 mm).
            rot_tol: Orientation tolerance in radians (default ~0.57°).
        """
        pos_diff = np.linalg.norm(np.array([a.x, a.y, a.z]) - np.array([b.x, b.y, b.z]))
        rot_a = R.from_euler("zyx", [a.rz, a.ry, a.rx])
        rot_b = R.from_euler("zyx", [b.rz, b.ry, b.rx])
        rot_diff = (rot_a.inv() * rot_b).magnitude()
        return bool(pos_diff < pos_tol and rot_diff < rot_tol)

    @staticmethod
    def _trapezoidal_duration(
        distance: float, speed: float, acceleration: float
    ) -> float:
        """Compute trapezoidal-profile duration for a single axis.

        Args:
            distance: Total travel distance (m or rad).
            speed: Maximum velocity (m/s or rad/s).
            acceleration: Acceleration (m/s² or rad/s²).

        Returns:
            Motion duration (s).
        """
        return trapezoidal_duration(distance, speed, acceleration)

    def _move_duration(
        self,
        current_angles: list[float],
        target_angles: list[float],
        control_speeds: list[float],
        control_accelerations: list[float],
    ) -> float:
        """Compute the maximum trapezoidal-profile duration across all joints.

        Args:
            current_angles: Current joint angles (rad).
            target_angles: Target joint angles (rad).
            control_speeds: Per-joint velocity limits (rad/s).
            control_accelerations: Per-joint acceleration limits (rad/s²).

        Returns:
            Duration (s) of the slowest joint.
        """
        return joint_duration(
            current_angles, target_angles, control_speeds, control_accelerations
        )

    def forward_kinematics(self, angles: list[float]) -> Pose:
        """Compute the TCP pose from joint angles.

        Args:
            angles: Joint angles (rad).

        Returns:
            :class:`Pose` (position in m, orientation in rad).
        """
        return self._kx.forward_kinematics(angles)

    def inverse_kinematics(
        self,
        pose: Pose,
        *,
        current_angles: list[float] | None = None,
    ) -> list[float]:
        """Solve IK for a desired TCP pose.

        Args:
            pose: Target TCP pose (position in m, orientation in rad).
            current_angles: Joint angles (rad) as IK seed;
                read from motors if None.

        Returns:
            Solved joint angles (rad).
        """
        current_angles = (
            current_angles if current_angles is not None else self.get_angles()
        )
        return self._kx.inverse_kinematics(pose, current_angles=current_angles)

    @_guard_parameters
    def calibrate_zero(self) -> None:
        self.reset_error()
        for motor in self._motors:
            motor.calibrate_zero()

    def set_position_kps(self, kps: list[float]) -> None:
        if len(kps) != len(self._motors):
            raise ValueError(f"KPS count must be 7, got {len(kps)}")
        for motor, kp in zip(self._motors, kps):
            motor.set_position_kp(kp)

    def set_velocity_kps(self, kps: list[float]) -> None:
        if len(kps) != len(self._motors):
            raise ValueError(f"KPS count must be 7, got {len(kps)}")
        for motor, kp in zip(self._motors, kps):
            motor.set_velocity_kp(kp)

    def set_velocity_kis(self, kis: list[float]) -> None:
        if len(kis) != len(self._motors):
            raise ValueError(f"KIS count must be 7, got {len(kis)}")
        for motor, ki in zip(self._motors, kis):
            motor.set_velicity_ki(ki)

    def set_velocity_filt_gains(self, gains: list[float]) -> None:
        if len(gains) != len(self._motors):
            raise ValueError(f"Gains count must be 7, got {len(gains)}")
        for motor, gain in zip(self._motors, gains):
            motor.set_velocity_filt_gain(gain)

    def close(self) -> None:
        """Release CAN resources; failures are raised and close may be retried."""
        close_arm(self)

    @_guard_parameters
    def set_joint_limits(self, limits: list[tuple[float, float]]) -> None:
        self._kx.set_joint_limits(limits)

    def get_joint_limits(self) -> list[tuple[float, float]]:
        return self._kx.get_joint_limits()

    def __enter__(self) -> "A7lite":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        return exit_arm(self, exc_val)
