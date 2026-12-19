import copy
import functools
import logging
import math
import threading
import time
import warnings
from dataclasses import asdict
from typing import Literal

import numpy as np
from scipy.spatial.transform import Rotation as R

from linkerbot_arm._transport import (
    _finish_cancelled_worker,
    arm_dispatcher,
    close_arm,
    exit_arm,
)
from linkerbot_arm._transport.targets import (
    ArmMotionQueueMixin,
    start_feedback_slots,
    stop_feedback_slots,
    submit_targets,
)
from linkerbot_arm.arm.common import ControlMode, Pose, State
from linkerbot_arm.arm.common._diagnostics import describe_motor
from linkerbot_arm.arm.common._discovery import check_motors
from linkerbot_arm.arm.common._motion import (
    joint_duration,
    point_duration,
    trapezoidal_duration,
    validate_target,
)
from linkerbot_arm.arm.common._stream import stream_positions, wait_target_delivery
from linkerbot_arm.arm.h75.consts import (
    BRAKE_JOINT_INDICES,
    MOVE_L_DEFAULT_ACCELERATION,
    MOVE_L_DEFAULT_ANGULAR_ACCELERATION,
    MOVE_L_DEFAULT_MAX_ANGULAR_VELOCITY,
    MOVE_L_DEFAULT_MAX_VELOCITY,
    MOVE_L_MAX_ACCELERATION,
    MOVE_L_MAX_ANGULAR_ACCELERATION,
    MOVE_L_MAX_MAX_ANGULAR_VELOCITY,
    MOVE_L_MAX_MAX_VELOCITY,
    NUM_JOINTS,
)
from linkerbot_arm.comm import CanInterface, CANMessageDispatcher
from linkerbot_arm.exceptions import (
    StateError,
    ValidationError,
    _EnableRollbackUnconfirmed,
)
from linkerbot_arm.feedback import ArmFeedback
from linkerbot_arm.motion_timer import CancellableHomeMixin, MotionTimer
from linkerbot_arm.polling import PollingPlan, _validate_polling_plan
from linkerbot_arm.snapshot import _ArmSnapshotMixin

from ._joint_trajectory import joint_profiles, prepare_joint
from ._linear_trajectory import plan_bounded_linear
from .model import CurrentState, H75MotorConfig
from .motor import H75Motor, SensorType

logger = logging.getLogger(__name__)
_HOLD_MAX_FEEDBACK_AGE_S = 0.5


def _guard_not_moving(method):
    @functools.wraps(method)
    def wrapper(self: "H75", *args, **kwargs):
        if self.is_moving():
            raise StateError("Cannot start new motion while arm is moving.")
        return method(self, *args, **kwargs)

    return wrapper


class H75(ArmMotionQueueMixin, CancellableHomeMixin, _ArmSnapshotMixin):
    """Seven-joint Weiyi arm, adapted from upstream 9041b05.

    PP uses the drive's S-curve position mode (0x06); CSP uses ordinary
    position mode (0x03). Only joints 1/2 have brakes. Torque is unavailable;
    use get_currents() for amperes. Motion completion is an estimate, not
    feedback-confirmed arrival.
    """

    def __init__(
        self,
        side: Literal["left", "right"],
        interface_name: str,
        interface_type: str = "socketcan",
        tcp_offset: list[float] = [0.0, 0.0, 0.0],
        world_frame: Literal["urdf", "maestro"] = "urdf",
        *,
        motor_configs: list[H75MotorConfig] | None = None,
    ) -> None:
        if side not in ("left", "right"):
            raise ValueError(f"side must be 'left' or 'right', got {side!r}")
        if world_frame not in ("urdf", "maestro"):
            raise ValueError(
                f"world_frame must be 'urdf' or 'maestro', got {world_frame!r}"
            )
        configs = (
            list(motor_configs)
            if motor_configs is not None
            else [H75MotorConfig()] * NUM_JOINTS
        )
        if len(configs) != NUM_JOINTS or any(
            not isinstance(c, H75MotorConfig) for c in configs
        ):
            raise ValidationError(
                "motor_configs must contain seven H75MotorConfig values"
            )
        self._closing = False
        self._close_lock = threading.Lock()
        with arm_dispatcher(
            self, "h75", side, interface_name, interface_type, CANMessageDispatcher
        ) as self._can_dispatcher:
            self._motors = [
                H75Motor(mid, self._can_dispatcher, **asdict(config))
                for mid, config in zip(
                    range(61, 68) if side == "left" else range(51, 58), configs
                )
            ]
            from linkerbot_arm.arm.kinetix import ArmKinetix

            self._kx: ArmKinetix = ArmKinetix.from_builtin(
                "h75", side, tcp_offset=tcp_offset, world_frame=world_frame
            )
            self._control_mode: ControlMode | None = None
            self._motion_timer = MotionTimer()
            # Standalone motors use their own lock. Within an arm, share the
            # admission lock so low-level writes and whole-arm snapshots agree.
            for motor in self._motors:
                motor._parameter_lock = self._motion_timer._lock
            self._closed: bool = False
            self._polling: bool = False
            self._check_motors()
            for motor in self._motors:
                motor.read_initial_state()
            for motor in self._motors:
                if not motor.has_initial_data():
                    raise StateError(
                        f"{describe_motor(motor._id)} did not report initial data."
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

    def start_polling(self, plan: PollingPlan) -> None:
        """Start the requested joint-state, current and temperature polling."""
        _validate_polling_plan(plan, model="H75", supports_current=True)
        self._require_connection()
        combined_interval = 1 / plan.joint_state_hz if plan.joint_state_hz else None
        poll_intervals = {}
        if plan.current_hz > plan.joint_state_hz:
            poll_intervals[SensorType.CURRENT] = 1 / plan.current_hz
        if plan.temperature_hz:
            poll_intervals[SensorType.TEMPERATURE] = 1 / plan.temperature_hz
        if self._polling:
            self.stop_polling()
        if combined_interval is None and not poll_intervals:
            return
        started = []
        slots = None
        try:
            if combined_interval is not None:
                slots = start_feedback_slots(
                    self._can_dispatcher,
                    combined_interval,
                    self._motors,
                    layout="separate",
                )
            for motor in self._motors:
                started.append(motor)
                motor.start_polling(
                    poll_intervals, combined_interval_s=combined_interval
                )
        except BaseException:
            if slots is not None:
                slots.close()
            for motor in started:
                motor.stop_polling()
            raise
        self._polling = True

    def stop_polling(self) -> None:
        stop_feedback_slots(getattr(self, "_can_dispatcher", None))
        for motor in self._motors:
            motor.stop_polling()
        self._polling = False

    def is_moving(self) -> bool:
        return self._motion_timer.is_moving()

    def wait_motion_done(self) -> None:
        self._motion_timer.wait_done()
        if self._control_mode == ControlMode.CSP:
            self._motion_timer._wait_worker_done(report_error=True)

    def _require_connection(self, *, allow_closing=False) -> None:
        if self._closed:
            raise StateError(
                "H75 connection is closed; close it and construct a new arm"
            )
        if (
            getattr(self, "_closing", False)
            and not allow_closing
            and not self._motion_timer._is_worker_thread()
        ):
            raise StateError("H75 connection is closing; new commands are unavailable")

    def _require_point_mode(self) -> None:
        self._require_connection()
        if self._control_mode not in (ControlMode.PP, ControlMode.CSP):
            raise StateError("Select an H75 control mode before motion")

    def _require_pp(self) -> None:
        self._require_point_mode()
        if self._control_mode != ControlMode.PP:
            raise StateError("H75 PP mode required")

    def _require_csp(self) -> None:
        self._require_point_mode()
        if self._control_mode != ControlMode.CSP:
            raise StateError("H75 CSP mode required")

    def set_control_mode(self, mode: ControlMode) -> None:
        with self._motion_timer._lock:
            self._require_connection()
            if mode not in (ControlMode.PP, ControlMode.CSP):
                raise ValidationError("H75 supports PP and CSP only")
            self._write_control_mode_while_disabled(mode, self._read_drive_states())

    def _read_drive_states(self) -> list[bool]:
        return [motor._read_enabled() for motor in self._motors]

    def _write_control_mode_while_disabled(self, mode, enabled):
        if self.is_moving() or any(enabled):
            raise StateError("Disable H75 before changing control mode")
        self._control_mode = None  # a partial write must never look complete
        for motor in self._motors:
            motor.set_control_mode(mode)
        self._control_mode = mode

    def enable(self) -> None:
        """Enable from a confirmed disabled state; repeated enable is read-only."""
        self._enable_checked()

    def _enable_checked(self) -> bool:
        with self._motion_timer._lock:
            self._require_connection()
            if getattr(self, "_enable_rollback_pending", False):
                raise _EnableRollbackUnconfirmed("H75 enable rollback is unconfirmed; call disable before enabling")
            enabled = self._read_drive_states()
            if all(enabled):
                modes = [motor._read_control_mode() for motor in self._motors]
                if len(set(modes)) != 1:
                    self._control_mode = None
                    raise StateError("H75 drives report different modes; disable before configuring")
                self._require_connection()
                self._control_mode = modes[0]
                return False
            if any(enabled):
                ids = [m._id for m, active in zip(self._motors, enabled) if active]
                raise StateError(f"H75 is partially enabled (motor IDs {ids}); disable before enabling")
            if self.is_moving():
                raise StateError("Cannot enable H75 during motion")
            # Invalidate a resume that is verifying drive state outside the lock.
            self._motion_timer.cancel()
            mode = self._control_mode or ControlMode.PP
            attempted = []
            try:
                self.reset_error()
                self._write_control_mode_while_disabled(mode, enabled)
                if (
                    getattr(self._motion_timer, "_halted", False)
                    or self._has_cancelled_motion_target()
                ):
                    # Replace the old drive reference before enabling again.
                    # Explicit enable still leaves any software stop latched.
                    self._hold_measured_position()
                for i, motor in enumerate(self._motors):
                    # An enable can reach the drive even if its status read times out.
                    attempted.append(i)
                    motor.enable()
                for i in BRAKE_JOINT_INDICES:
                    self._motors[i].release_brake()
                time.sleep(0.1)
                self._require_connection()
            except BaseException as error:
                self._control_mode = None
                failures = self._disable_joints(attempted)
                if failures:
                    self._enable_rollback_pending = True
                    self._pause_motion_targets()
                if failures and isinstance(error, Exception):
                    raise _EnableRollbackUnconfirmed(
                        f"H75 enable failed: {error}; rollback unconfirmed: "
                        + "; ".join(f"{joint}: {failure}" for joint, failure in failures)
                    ) from error
                raise
            return True

    def _disable_joints(self, indices):
        errors = []
        failed_brakes = set()
        for i in BRAKE_JOINT_INDICES:
            if i not in indices:
                continue
            try:
                self._motors[i].lock_brake()
            except BaseException as error:
                failed_brakes.add(i)
                errors.append((f"joint {i + 1} brake", error))
                logger.error("H75 joint %d brake failed; skipping its disable: %s", i + 1, error)
        for i in indices:
            if i in failed_brakes:
                continue
            try:
                self._motors[i].disable()
            except BaseException as error:
                errors.append((f"joint {i + 1} disable", error))
                logger.error("H75 joint %d disable failed: %s", i + 1, error)
        return errors

    def disable(self) -> None:
        with self._motion_timer._lock:
            was_halted = getattr(self._motion_timer, "_halted", False)
            self._pause_motion_targets()
            errors = self._disable_joints(range(len(self._motors)))
            if errors:
                raise errors[0][1]
            self._enable_rollback_pending = False
            if not was_halted:
                self._release_motion_targets()

    def reset_error(self) -> None:
        self._require_connection()
        for motor in self._motors:
            motor.reset_error()

    def emergency_stop(self) -> None:
        """Cancel motion and request a hold using fresh measured positions."""
        with self._motion_timer._lock:
            self._pause_motion_targets()
            if any(motor._enabled for motor in self._motors):
                self._hold_measured_position(allow_closing=True)

    def _hold_measured_position(self, *, complete=False, allow_closing=False):
        self._require_connection(allow_closing=allow_closing)
        try:
            angles = [
                motor._fresh_position(
                    max_age_s=_HOLD_MAX_FEEDBACK_AGE_S, complete=complete
                )
                for motor in self._motors
            ]
        except StateError as error:
            raise StateError(f"{error}; position hold unconfirmed") from error
        with self._holding_targets():
            self._submit_angles(
                angles, check_limits=False, hold=True, allow_closing=allow_closing
            )

    def set_angles(self, angles: list[float]) -> None:
        """Stream a seven-joint PP/CSP target; replace any unstarted target."""
        with self._motion_timer._lock:
            self._require_point_mode()
            self._require_direct_target()
            self._submit_angles(angles, use_feedback_slot=True)

    def _set_angles(self, angles: list[float], *, check_limits: bool = True) -> None:
        with self._motion_timer._lock:
            if (
                self._motion_timer._stream_active
                and not self._motion_timer._is_worker_thread()
            ):
                raise StateError(
                    "Cannot submit external targets during an H75 host trajectory"
                )
            self._submit_angles(angles, check_limits=check_limits)

    def _submit_angles(
        self,
        angles,
        *,
        check_limits=True,
        hold=False,
        allow_closing=False,
        use_feedback_slot=False,
    ):
        """Submit under the motion lock; only an explicit hold bypasses the stop."""
        self._require_connection(allow_closing=allow_closing)
        if not hold:
            self._motion_timer._require_admission()
        if self._control_mode is None:
            raise StateError(
                "H75 control mode is unknown; select a mode before sending targets"
            )
        validate_target(self, angles, check_limits=check_limits)
        submit_targets(
            (m._prepare_angle(a) for m, a in zip(self._motors, angles)),
            enforce_age=not hold,
            use_feedback_slot=use_feedback_slot,
            latest=use_feedback_slot,
        )

    def _require_parameter_write(self):
        self._require_connection()
        if self.is_moving() and not self._motion_timer._is_worker_thread():
            raise StateError(
                "Cannot change H75 parameters during active motion; stop it first"
            )

    def _validate_profiles(self, values: list[float], *, velocity: bool) -> None:
        self._require_parameter_write()
        if len(values) != NUM_JOINTS:
            raise ValueError(f"Expected {NUM_JOINTS} profile values, got {len(values)}")
        for motor, value in zip(self._motors, values):
            motor._encode_profile(value, velocity=velocity)

    def set_velocities(self, velocities: list[float]) -> None:
        with self._motion_timer._lock:
            self._validate_profiles(velocities, velocity=True)
            for motor, value in zip(self._motors, velocities):
                motor.set_velocity(value)

    def set_accelerations(self, accelerations: list[float]) -> None:
        with self._motion_timer._lock:
            self._validate_profiles(accelerations, velocity=False)
            for motor, value in zip(self._motors, accelerations):
                motor.set_acceleration(value)
                motor.set_deceleration(value)

    def set_decelerations(self, decelerations: list[float]) -> None:
        with self._motion_timer._lock:
            self._validate_profiles(decelerations, velocity=False)
            for motor, value in zip(self._motors, decelerations):
                motor.set_deceleration(value)

    def get_control_decelerations(self) -> list[float]:
        with self._motion_timer._lock:
            return [motor.control_deceleration.acceleration for motor in self._motors]

    _snapshot_third_field = "current"

    def _read_feedback(self) -> ArmFeedback:
        """Return cache-only joint feedback with measured current in amperes."""
        joints = tuple(motor._snapshot_feedback() for motor in self._motors)
        connected = (
            not self._closed
            and not self._closing
            and getattr(self, "_bus_error", None) is None
        )
        return ArmFeedback(
            joints, connected, measured_fields=("angle", "velocity", "current")
        )

    def get_currents(self) -> list[float]:
        return [motor.current.current for motor in self._motors]

    def get_current_states(self) -> list[CurrentState]:
        return [motor.current for motor in self._motors]

    def get_state(self) -> State:
        return State(
            pose=self.get_pose(),
            joint_angles=[motor.angle for motor in self._motors],
            joint_control_angles=[motor.control_angle for motor in self._motors],
            joint_velocities=[motor.velocity for motor in self._motors],
            joint_control_velocities=(
                [motor.control_velocity for motor in self._motors]
                if all(m._control_velocity is not None for m in self._motors)
                else []
            ),
            joint_control_acceleration=[
                motor.control_acceleration for motor in self._motors
            ],
            joint_torques=None,
            joint_temperatures=[motor.temperature for motor in self._motors],
        )

    def get_angles(self) -> list[float]:
        return [motor.angle.angle for motor in self._motors]

    def get_control_angles(self) -> list[float]:
        return [motor.control_angle.angle for motor in self._motors]

    def get_velocities(self) -> list[float]:
        return [motor.velocity.velocity for motor in self._motors]

    def get_control_velocities(self) -> list[float]:
        with self._motion_timer._lock:
            return [motor.control_velocity.velocity for motor in self._motors]

    def get_control_acceleration(self) -> list[float]:
        with self._motion_timer._lock:
            return [motor.control_acceleration.acceleration for motor in self._motors]

    def get_torques(self) -> list[float]:
        raise StateError(
            "H75 torque conversion is unavailable; use get_currents() for amperes"
        )

    def get_temperatures(self) -> list[float]:
        return [motor.temperature.temperature for motor in self._motors]

    def get_pose(self) -> Pose:
        return self._kx.forward_kinematics(self.get_angles())

    def home(self, *, blocking: bool = True) -> None:
        self.move_j([0.0] * NUM_JOINTS, blocking=blocking)

    def _execute_csp_point(self, target, **limits):
        if not wait_target_delivery(self):
            return
        start, profiles, points = prepare_joint(self, target, **limits)
        stream_positions(
            self,
            points,
            check_limits=False,
            joint_profile=(start, *profiles),
            wait_for_delivery=True,
        )

    @_guard_not_moving
    def move_j(
        self,
        target_joints: list[float],
        *,
        blocking: bool = True,
        max_velocity: float | list[float] | None = None,
        acceleration: float | list[float] | None = None,
        deceleration: float | list[float] | None = None,
    ) -> None:
        self._require_point_mode()
        validate_target(self, target_joints)
        target_joints = list(target_joints)
        if self._control_mode == ControlMode.CSP:
            limits = copy.deepcopy(
                dict(
                    max_velocity=max_velocity,
                    acceleration=acceleration,
                    deceleration=deceleration,
                )
            )
            self._motion_timer._run_stream(
                lambda: self._execute_csp_point(target_joints, **limits),
                blocking=blocking,
                guard=self._require_csp,
            )
            return
        if any(v is not None for v in (max_velocity, acceleration, deceleration)):
            raise ValidationError(
                "PP uses set_velocities()/set_accelerations()/set_decelerations(); inline limits are for CSP"
            )
        with self._motion_timer._lock:
            self._require_pp()
            self._motion_timer._start_with_target(
                lambda: point_duration(self, target_joints),
                lambda: self._set_angles(target_joints),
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
        max_velocity: float | list[float] | None = None,
        acceleration: float | list[float] | None = None,
        deceleration: float | list[float] | None = None,
    ) -> None:
        self._require_point_mode()
        current_angles = None if current_angles is None else list(current_angles)

        def plan():
            angles = self.get_angles() if current_angles is None else current_angles
            target = self.inverse_kinematics(target_pose, current_angles=angles)
            validate_target(self, target)
            return target

        if self._control_mode == ControlMode.CSP:
            target_pose = copy.deepcopy(target_pose)
            limits = copy.deepcopy(
                dict(
                    max_velocity=max_velocity,
                    acceleration=acceleration,
                    deceleration=deceleration,
                )
            )

            def execute():
                target = plan()
                if not self._motion_timer._wait_cancelled(0):
                    self._execute_csp_point(target, **limits)

            self._motion_timer._run_stream(
                execute,
                blocking=blocking,
                guard=self._require_csp,
            )
            return
        if any(v is not None for v in (max_velocity, acceleration, deceleration)):
            raise ValidationError(
                "PP uses set_velocities()/set_accelerations()/set_decelerations(); inline limits are for CSP"
            )
        self._motion_timer._plan_and_start(
            plan,
            lambda target: point_duration(self, target),
            lambda target: self._set_angles(target, check_limits=False),
            guard=self._require_pp,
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
        joint_max_velocity: float | list[float] | None = None,
        joint_acceleration: float | list[float] | None = None,
        joint_deceleration: float | list[float] | None = None,
    ) -> None:
        """Plan and stream a line without changing the drive's PP profile.

        Joint limits retime the entire line together. PP always uses cached
        drive limits; optional host limits can only tighten them. CSP can use
        explicit host limits without reading or writing PP parameters.
        """
        for name, value, maximum in (
            ("max_velocity", max_velocity, MOVE_L_MAX_MAX_VELOCITY),
            (
                "max_angular_velocity",
                max_angular_velocity,
                MOVE_L_MAX_MAX_ANGULAR_VELOCITY,
            ),
            ("acceleration", acceleration, MOVE_L_MAX_ACCELERATION),
            (
                "angular_acceleration",
                angular_acceleration,
                MOVE_L_MAX_ANGULAR_ACCELERATION,
            ),
        ):
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or not 0 < value <= maximum
            ):
                raise ValidationError(f"{name} must be finite and in (0, {maximum}]")
        target_pose = copy.deepcopy(target_pose)
        current_pose = copy.deepcopy(current_pose)
        current_angles = None if current_angles is None else list(current_angles)
        for name, pose in (
            ("target_pose", target_pose),
            ("current_pose", current_pose),
        ):
            if pose is not None and not all(math.isfinite(v) for v in pose.to_list()):
                raise ValidationError(f"{name} components must be finite")

        self._require_connection()
        if self._control_mode is None:
            raise StateError("Select an H75 control mode before motion")
        with self._motion_timer._stream_scope(guard=self._require_connection) as active:
            if not active:
                return
            self._require_connection()
            if self._control_mode is None:
                raise StateError("Select an H75 control mode before motion")
            self._last_move_l_plan = None
            supplied = any(
                v is not None
                for v in (joint_max_velocity, joint_acceleration, joint_deceleration)
            )
            profiles = (
                joint_profiles(
                    self,
                    max_velocity=joint_max_velocity,
                    acceleration=joint_acceleration,
                    deceleration=joint_deceleration,
                )
                if supplied
                else None
            )
            if self._control_mode == ControlMode.PP:
                drive_profiles = joint_profiles(self)
                profiles = (
                    drive_profiles
                    if profiles is None
                    else [
                        [min(a, b) for a, b in zip(host, drive)]
                        for host, drive in zip(profiles, drive_profiles)
                    ]
                )
            if not wait_target_delivery(self):
                return
            if current_angles is not None:
                validate_target(self, current_angles)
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
                validate_target(self, current_angles)
                current_pose = self._kx.forward_kinematics(current_angles)

            waypoints, summary = plan_bounded_linear(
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
                self._last_move_l_plan = summary
                # PP retains the caller's drive profile. CSP writes no profile.
                # Both use the same line, globally retimed before submission.
                stream_positions(
                    self,
                    waypoints,
                    check_limits=False,
                    joint_profile=None
                    if profiles is None
                    else (current_angles, *profiles),
                    wait_for_delivery=True,
                )

    def get_last_move_l_plan(self) -> dict | None:
        """Return the last accepted nominal plan, without CAN I/O.

        Duration excludes planning, bus delays and physical settling. Peaks
        describe position commands at 10 ms, not measured motor motion.
        """
        return copy.deepcopy(getattr(self, "_last_move_l_plan", None))

    def _validate_gains(self, values: list[float]) -> None:
        self._require_parameter_write()
        if len(values) != NUM_JOINTS:
            raise ValueError(f"Expected {NUM_JOINTS} gain values, got {len(values)}")
        for motor, value in zip(self._motors, values):
            motor._encode_gain(value)

    def set_position_kps(self, kps: list[float]) -> None:
        with self._motion_timer._lock:
            self._validate_gains(kps)
            for motor, value in zip(self._motors, kps):
                motor.set_position_kp(value)

    def set_velocity_kps(self, kps: list[float]) -> None:
        with self._motion_timer._lock:
            self._validate_gains(kps)
            for motor, value in zip(self._motors, kps):
                motor.set_velocity_kp(value)

    def set_velocity_kis(self, kis: list[float]) -> None:
        with self._motion_timer._lock:
            self._validate_gains(kis)
            for motor, value in zip(self._motors, kis):
                motor.set_velocity_ki(value)

    def calibrate_zero(self) -> None:
        with self._motion_timer._lock:
            self._require_connection()
            if self.is_moving() or any(m.enabled for m in self._motors):
                raise StateError(
                    "Disable H75 and place it at mechanical zero before calibration"
                )
            self.reset_error()
            for motor in self._motors:
                motor.calibrate_zero()

    def forward_kinematics(self, angles: list[float]) -> Pose:
        return self._kx.forward_kinematics(angles)

    def inverse_kinematics(
        self,
        pose: Pose,
        *,
        current_angles: list[float] | None = None,
    ) -> list[float]:
        current_angles = (
            current_angles if current_angles is not None else self.get_angles()
        )
        return self._kx.inverse_kinematics(pose, current_angles=current_angles)

    def set_joint_limits(self, limits: list[tuple[float, float]]) -> None:
        with self._motion_timer._lock:
            self._require_parameter_write()
            self._kx.set_joint_limits(limits)

    def get_joint_limits(self) -> list[tuple[float, float]]:
        return self._kx.get_joint_limits()

    def close(self) -> None:
        """Finish owned work/restoration before marking the connection closed."""
        timer = self._motion_timer
        if timer._is_worker_thread():
            raise StateError(
                "Cannot close H75 from its active motion worker; stop first and close after it returns"
            )
        with self._close_lock:
            if getattr(self, "_resources_closed", False):
                return
            with timer._lock:
                self._closing = True
                active_worker = not timer._worker_done.is_set()
                was_closed = self._closed
            self._disconnect_snapshots()
            primary = None
            try:
                timer._wait_worker_done(report_error=active_worker)
                if not was_closed:
                    self.wait_motion_done()
            except BaseException as error:
                primary = error
                # Cancellation wakes timer waits before streaming cleanup ends.
                # Keep the bus open until that cleanup has actually run.
                _finish_cancelled_worker(timer)
            finally:
                self._closed = True
                try:
                    close_arm(self)
                except BaseException:
                    if primary is None:
                        raise
                    logger.exception(
                        "H75 connection cleanup also failed; close may be retried"
                    )
                finally:
                    timer._worker_error = None
            if primary is not None:
                raise primary

    def __enter__(self) -> "H75":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        return exit_arm(self, exc_val)

    @staticmethod
    def _poses_close(
        a: Pose, b: Pose, pos_tol: float = 1e-3, rot_tol: float = 1e-2
    ) -> bool:
        pos_diff = np.linalg.norm(np.array([a.x, a.y, a.z]) - np.array([b.x, b.y, b.z]))
        rot_a = R.from_euler("zyx", [a.rz, a.ry, a.rx])
        rot_b = R.from_euler("zyx", [b.rz, b.ry, b.rx])
        rot_diff = (rot_a.inv() * rot_b).magnitude()
        return bool(pos_diff < pos_tol and rot_diff < rot_tol)

    @staticmethod
    def _trapezoidal_duration(
        distance: float, speed: float, acceleration: float
    ) -> float:
        return trapezoidal_duration(distance, speed, acceleration)

    def _move_duration(
        self,
        current_angles: list[float],
        target_angles: list[float],
        control_speeds: list[float],
        control_accelerations: list[float],
    ) -> float:
        # Recheck under _start_with_target's lock: mode may have changed while
        # move_p was solving IK, before motion ownership was acquired.
        self._require_pp()
        decelerations = self.get_control_decelerations()
        # A conservative trapezoidal estimate using the smaller ramp limit.
        # The drive uses an S-curve; this is not feedback-confirmed arrival.
        joint_duration(current_angles, target_angles, control_speeds, decelerations)
        if len(control_accelerations) != NUM_JOINTS:
            raise StateError("Missing H75 acceleration profile")
        joint_duration(
            current_angles, target_angles, control_speeds, control_accelerations
        )
        return joint_duration(
            current_angles,
            target_angles,
            control_speeds,
            [min(a, d) for a, d in zip(control_accelerations, decelerations)],
        )

    def save_params(self) -> None:
        with self._motion_timer._lock:
            self._require_connection()
            if self.is_moving():
                raise StateError("Cannot save H75 parameters during motion")
            for motor in self._motors:
                motor._save_params()
