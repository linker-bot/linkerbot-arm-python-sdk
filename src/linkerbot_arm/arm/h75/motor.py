"""H75 joint motor driver (CAN, IQ24 big-endian).

Public surface mirrors :class:`linkerbot_arm.arm.a7.motor.A7Motor` so the arm
class can loop over motors uniformly. Wire encoding follows the H75 protocol V1.02
manual (not A7's IEEE float little-endian firmware fork).
"""

from __future__ import annotations

import logging
import math
import struct
import threading
import time
from enum import Enum, IntEnum

import can

from linkerbot_arm._transport.can import subscribe_motor
from linkerbot_arm._transport.reception import feedback_received_at
from linkerbot_arm._transport.targets import (
    PreparedTarget,
    active_feedback_slots,
    submit_targets,
)
from linkerbot_arm.arm.common import ControlMode
from linkerbot_arm.arm.common._diagnostics import describe_motor
from linkerbot_arm.arm.common.model import (
    AccelerationState,
    AngleState,
    TemperatureState,
    VelocityState,
)
from linkerbot_arm.arm.h75.iq24 import (
    DEFAULT_GEAR_RATIO,
    DEFAULT_RPM_FULL_SCALE,
    PROFILE_VELOCITY_SCALE,
    float_to_iq24_be,
    iq8_be_to_float,
    iq24_be_to_float,
    joint_rad_s2_to_profile_accel_iq,
    joint_rad_s_to_profile_velocity_iq,
    joint_rad_to_motor_rev,
    motor_rev_to_joint_rad,
    motor_rpm_to_joint_rad_s,
    profile_accel_iq_to_joint_rad_s2,
    profile_velocity_iq_to_joint_rad_s,
)
from linkerbot_arm.comm import CANMessageDispatcher
from linkerbot_arm.enable_state import (
    JointEnableState,
    _check_enable,
    _enable_wait_lock,
    _MotorEnableFeedback,
)
from linkerbot_arm.exceptions import StateError, TimeoutError, ValidationError
from linkerbot_arm.feedback import JointFeedback
from linkerbot_arm.periodic import PeriodicTask, scheduler_for
from linkerbot_arm.relay import DataRelay

from .model import CurrentState, H75MotorConfig

logger = logging.getLogger(__name__)

# Placeholder current full-scale from H75 protocol examples until per-joint table.
_DEFAULT_CURRENT_FULL_SCALE_A = 33.0


class SensorType(IntEnum):
    """Sensor types that support background polling."""

    POSITION = 0x06
    CURRENT = 0x04
    VELOCITY = 0x05
    TEMPERATURE = 0x5F


_SENSORS_BY_COMMAND = {int(sensor): sensor for sensor in SensorType}
_MOTION_SENSORS = (SensorType.POSITION, SensorType.VELOCITY, SensorType.CURRENT)
_COMBINED_QUERY = 0x94
_COMBINED_PROBE_TIMEOUT_S = 0.05
_COMBINED_STALE_AFTER_S = 0.10


class InternalSensorType(IntEnum):
    ENABLED = 0x2B
    CONTROL_MODE = 0x55
    ACCELERATION = 0x1D
    POSITION_KP = 0x19
    VELOCITY_KP = 0x17
    VELOCITY_KI = 0x18
    # H75 handshake / heartbeat. A7 uses 0x01 for version reads.
    HANDSHAKE = 0x00
    SERIAL_NUMBER = 0x02


class _ControlModeValue(int, Enum):
    """H75 mode table (appendix B).

    ``PP`` → ``0x06`` position trapezoid (S-curve).
    ``CSP`` → ``0x03`` ordinary position (no drive-side profile; streaming).
    """

    POSITION = 0x03
    PP = 0x06


_CONTROL_MODE_MAP = {
    ControlMode.PP: _ControlModeValue.PP,
    ControlMode.CSP: _ControlModeValue.POSITION,
}


class H75Motor(_MotorEnableFeedback):
    def __init__(
        self,
        id: int,
        dispatcher: CANMessageDispatcher,
        *,
        gear_ratio: float = DEFAULT_GEAR_RATIO,
        rpm_full_scale: float = DEFAULT_RPM_FULL_SCALE,
        current_full_scale_a: float = _DEFAULT_CURRENT_FULL_SCALE_A,
        profile_velocity_scale: float = PROFILE_VELOCITY_SCALE,
    ) -> None:
        self.config = H75MotorConfig(
            gear_ratio, rpm_full_scale, current_full_scale_a, profile_velocity_scale
        )
        self._id = id
        self._enable_query_lock = threading.Lock()
        self._init_enable_feedback()
        self._dispatcher = dispatcher
        self._gear_ratio = gear_ratio
        self._rpm_full_scale = rpm_full_scale
        self._current_full_scale_a = current_full_scale_a
        self._profile_velocity_scale = profile_velocity_scale

        self._angle: AngleState
        self._velocity: VelocityState
        self._current: CurrentState
        self._temperature: TemperatureState

        self._enabled: bool | None = None
        self._brake_release_started_at: float | None = None
        self._last_disabled_at = -math.inf
        self._control_angle: AngleState
        self._control_velocity: VelocityState | None = None
        self._control_deceleration: AccelerationState | None = None
        self._control_acceleration: AccelerationState
        self._position_kp: float
        self._velocity_kp: float
        self._velocity_ki: float

        self._read_relays: dict[int, DataRelay[bytes]] = {}
        self._relays_lock = threading.Lock()
        self._parameter_lock = threading.RLock()
        self._stop_event = threading.Event()
        self._combined_active = False
        self._combined_received_at = None
        # Each pair is a measured value plus its host monotonic receive time.
        self._motion_feedback: dict[SensorType, tuple[float, float]] = {}
        self._snapshot_received = None

        subscribe_motor(dispatcher, self._on_message, id)

    @property
    def gear_ratio(self) -> float:
        return self._gear_ratio

    @property
    def angle(self) -> AngleState:
        return self._angle

    @property
    def velocity(self) -> VelocityState:
        return self._velocity

    @property
    def current(self) -> CurrentState:
        return self._current

    @property
    def temperature(self) -> TemperatureState:
        return self._temperature

    @property
    def control_angle(self) -> AngleState:
        return self._control_angle

    @property
    def control_velocity(self) -> VelocityState:
        with self._parameter_lock:
            if self._control_velocity is None:
                raise StateError(
                    "H75 profile velocity unknown; call set_velocities() before motion"
                )
            return self._control_velocity

    @property
    def control_deceleration(self) -> AccelerationState:
        with self._parameter_lock:
            if self._control_deceleration is None:
                raise StateError(
                    "H75 profile deceleration unknown; call set_accelerations() or set_decelerations() before motion"
                )
            return self._control_deceleration

    @property
    def torque(self):
        raise StateError("H75 torque is unavailable; current feedback is in amperes")

    @property
    def control_acceleration(self) -> AccelerationState:
        with self._parameter_lock:
            return self._control_acceleration

    @property
    def enabled(self) -> bool:
        if self._enabled is None:
            raise StateError(
                f"{describe_motor(self._id)} enable state is unknown; read back or disable before continuing"
            )
        return self._enabled

    @property
    def position_kp(self) -> float:
        with self._parameter_lock:
            return self._position_kp

    @property
    def velocity_kp(self) -> float:
        with self._parameter_lock:
            return self._velocity_kp

    @property
    def velocity_ki(self) -> float:
        with self._parameter_lock:
            return self._velocity_ki

    def _send(self, data: bytes) -> None:
        msg = can.Message(
            arbitration_id=self._id,
            data=data,
            is_extended_id=False,
        )
        self._dispatcher.send(msg)

    def _send_checked(self, data: bytes, timeout_s: float = 1.0) -> None:
        _check_enable()
        sender = getattr(self._dispatcher, "_send_checked", None)
        if sender is None:
            raise StateError(
                "H75 lifecycle requires a dispatcher with checked-send support"
            )
        sender(
            can.Message(arbitration_id=self._id, data=data, is_extended_id=False),
            timeout_s=timeout_s,
        )

    def _query_enabled(self, timeout_s: float = 1.0) -> bool:
        """Read the drive without changing lifecycle state in the caller."""
        value = self._read_register(InternalSensorType.ENABLED, timeout_s)[0]
        if value not in (0, 1):
            raise StateError(
                f"{describe_motor(self._id)} returned invalid enable state {value}"
            )
        return bool(value)

    def _read_enabled(self, timeout_s: float = 1.0) -> bool:
        self._enabled = None
        enabled = self._query_enabled(timeout_s)
        self._enabled = enabled
        self._enable_pending = False
        return enabled

    def _read_control_mode(self, timeout_s: float = 1.0) -> ControlMode:
        raw = self._read_register(InternalSensorType.CONTROL_MODE, timeout_s)[0]
        for mode, value in _CONTROL_MODE_MAP.items():
            if value == raw:
                return mode
        raise StateError(
            f"{describe_motor(self._id)} reports unsupported mode 0x{raw:02X}"
        )

    def _on_message(self, msg: can.Message) -> None:
        if (
            msg.arbitration_id != self._id
            or msg.is_extended_id
            or msg.is_remote_frame
            or msg.is_error_frame
            or msg.is_fd
            or msg.dlc != len(msg.data)
            or not 2 <= len(msg.data) <= 8
        ):
            return
        cmd = msg.data[0]
        if cmd == _COMBINED_QUERY:
            if len(msg.data) != 8:
                return
            if self._combined_active:
                self._update_combined_feedback(msg.data)
        elif cmd == SensorType.TEMPERATURE:
            if len(msg.data) not in (2, 3, 5, 8):
                return
        elif (
            cmd
            not in (
                InternalSensorType.HANDSHAKE,
                InternalSensorType.ENABLED,
                InternalSensorType.CONTROL_MODE,
            )
            and len(msg.data) < 5
        ):
            return
        if cmd == InternalSensorType.ENABLED:
            received = feedback_received_at()
            if msg.data[1] == 0:
                # A status read may observe a drive disabled outside this SDK.
                # Don't acquire the motion lock from the CAN receive thread.
                self._last_disabled_at = max(self._last_disabled_at, received)
            self._publish_enable_feedback(
                JointEnableState(
                    self._id,
                    bool(msg.data[1]) if msg.data[1] in (0, 1) else None,
                    received,
                    error=None if msg.data[1] in (0, 1) else "Invalid enable state",
                )
            )
        with self._relays_lock:
            relay = self._read_relays.get(cmd)
        if relay is not None:
            data = bytes(msg.data[1:])
            sensor = _SENSORS_BY_COMMAND.get(cmd)
            if sensor is not None:
                # An expired wait does not invalidate a real measurement.
                # Update before waking the scheduler or a synchronous reader.
                self._consume_poll(sensor, data)
            relay.push(data)

    def _update_combined_feedback(self, data: bytes) -> None:
        # The signed 24-bit position field is Q16; both signed 16-bit
        # normalized fields are Q14. Use the existing per-joint scales.
        position = int.from_bytes(data[1:4], "big", signed=True) / 65536
        velocity, current = struct.unpack_from(">hh", data, 4)
        now = time.time()
        self._angle = AngleState(
            angle=motor_rev_to_joint_rad(position, self._gear_ratio), timestamp=now
        )
        self._velocity = VelocityState(
            velocity=motor_rpm_to_joint_rad_s(
                velocity * (self._rpm_full_scale / 16384), self._gear_ratio
            ),
            timestamp=now,
        )
        self._current = CurrentState(
            current=current * (self._current_full_scale_a / 16384), timestamp=now
        )
        received = feedback_received_at()
        self._motion_feedback.update(
            {
                SensorType.POSITION: (self._angle.angle, received),
                SensorType.VELOCITY: (self._velocity.velocity, received),
                SensorType.CURRENT: (self._current.current, received),
            }
        )
        self._combined_received_at = received
        if (notify := self._snapshot_received) is not None:
            notify(self)

    def _snapshot_feedback(self) -> JointFeedback:
        samples = self._motion_feedback.copy()
        missing = (math.nan, None)
        angle, angle_time = samples.get(SensorType.POSITION, missing)
        velocity, velocity_time = samples.get(SensorType.VELOCITY, missing)
        current, current_time = samples.get(SensorType.CURRENT, missing)
        return JointFeedback(
            angle=angle,
            velocity=velocity,
            angle_received_at=angle_time,
            velocity_received_at=velocity_time,
            current=current,
            current_received_at=current_time,
        )

    def _fresh_position(self, *, max_age_s: float, complete: bool) -> float:
        samples = self._motion_feedback.copy()
        now = time.monotonic()
        fields = _MOTION_SENSORS if complete else (SensorType.POSITION,)
        for field in fields:
            sample = samples.get(field)
            if sample is None or (
                not math.isfinite(sample[0]) or not 0 <= now - sample[1] <= max_age_s
            ):
                raise StateError(
                    f"H75 motor {self._id} requires fresh {field.name.lower()} feedback"
                )
        return samples[SensorType.POSITION][0]

    def _get_relay(self, cmd: int) -> DataRelay[bytes]:
        with self._relays_lock:
            relay = self._read_relays.get(cmd)
            if relay is None:
                relay = self._read_relays[cmd] = DataRelay()
            return relay

    def _read_register(self, cmd: int, timeout_s: float = 1.0) -> bytes:
        relay = self._get_relay(cmd)
        try:
            return relay.request(lambda: self._send(bytes([cmd])), timeout_s)
        except TimeoutError as error:
            raise TimeoutError(
                f"{describe_motor(self._id)} register 0x{cmd:02X} read timed out ({timeout_s}s)"
            ) from error

    def _read_iq24(self, cmd: int, timeout_s: float = 1.0) -> float:
        return iq24_be_to_float(self._read_register(cmd, timeout_s))

    def _decode_sensor(self, sensor_type: SensorType, data: bytes) -> float:
        match sensor_type:
            case SensorType.POSITION:
                return motor_rev_to_joint_rad(iq24_be_to_float(data), self._gear_ratio)
            case SensorType.VELOCITY:
                frac = iq24_be_to_float(data)
                motor_rpm = frac * self._rpm_full_scale
                return motor_rpm_to_joint_rad_s(motor_rpm, self._gear_ratio)
            case SensorType.CURRENT:
                frac = iq24_be_to_float(data)
                return frac * self._current_full_scale_a
            case SensorType.TEMPERATURE:
                return iq8_be_to_float(data)
        raise ValidationError(f"Unsupported sensor type: {sensor_type!r}")

    def _save_params(self) -> None:
        self._send_checked(bytes([0x0D]))
        time.sleep(0.001)

    def set_control_mode(self, mode: ControlMode) -> None:
        if mode not in _CONTROL_MODE_MAP:
            raise ValidationError(
                "H75Motor only supports ControlMode.PP (0x06 S-curve) "
                f"and ControlMode.CSP (0x03 position); got {mode!r}"
            )
        mode_byte = _CONTROL_MODE_MAP[mode]
        self._send_checked(bytes([0x07, int(mode_byte)]))

    def _query_enable_state(self, timeout_s: float = 1.0) -> JointEnableState:
        with _enable_wait_lock(self._enable_query_lock):
            after = time.monotonic()
            value = self._read_register(InternalSensorType.ENABLED, timeout_s)[0]
            if value not in (0, 1):
                raise StateError(
                    f"Motor {self._id} returned invalid enable state {value}"
                )
            sample = self._enable_feedback
            if sample is None or sample.received_at < after:
                raise StateError(f"Motor {self._id} has no fresh enable feedback")
            return sample

    def _request_enable(self) -> None:
        with self._parameter_lock:
            self._enabled = None
            self._brake_release_started_at = None
            with self._enable_command(True):
                self._send_checked(bytes([0x2A, 0x01]))

    def enable(self) -> None:
        self._request_enable()
        if not self._read_enabled():
            raise StateError(f"{describe_motor(self._id)} did not confirm enable")

    def disable(self) -> None:
        with self._parameter_lock:
            self._enabled = None
            self._brake_release_started_at = None
            with self._enable_command(False):
                self._send_checked(bytes([0x2A, 0x00]))
            if self._read_enabled():
                raise StateError(f"{describe_motor(self._id)} did not confirm disable")

    @property
    def _brake_release_sent(self) -> bool:
        """Host send evidence only; the protocol has no brake position reply."""
        started = self._brake_release_started_at
        return started is not None and started > self._last_disabled_at

    def release_brake(self) -> None:
        """Open brake (``0xF4 01``; H75 J1–J2 only)."""
        with self._parameter_lock:
            self._brake_release_started_at = None
            started = time.monotonic()
            self._send_checked(bytes([0xF4, 0x01]))
            # A disabled reply received during the send supersedes this attempt.
            self._brake_release_started_at = started

    def lock_brake(self) -> None:
        """Lock brake (``0xF4 00``; H75 J1–J2 only)."""
        with self._parameter_lock:
            self._brake_release_started_at = None
            self._send_checked(bytes([0xF4, 0x00]))

    def calibrate_zero(self) -> None:
        self._send_checked(bytes([0x87]))
        self._save_params()

    def reset_error(self) -> None:
        self._send_checked(bytes([0xFE]))

    def _encode_angle(self, angle: float) -> bytes:
        self._finite(angle, "angle")
        revolutions = joint_rad_to_motor_rev(angle, self._gear_ratio)
        if not -(1 << 7) <= revolutions <= ((1 << 31) - 1) / (1 << 24):
            raise ValidationError("angle exceeds the signed IQ24 position range")
        return float_to_iq24_be(revolutions)

    @staticmethod
    def _finite(value: float, name: str) -> None:
        if (
            isinstance(value, bool)
            or not isinstance(value, (float, int))
            or not math.isfinite(value)
        ):
            raise ValidationError(f"{name} must be a finite number")

    def _encode_profile(self, value: float, *, velocity: bool) -> tuple[bytes, float]:
        self._finite(value, "velocity" if velocity else "acceleration")
        maximum = self.config.max_velocity if velocity else self.config.max_acceleration
        minimum = 0.0 if velocity else 1e-4
        if not minimum <= value <= maximum:
            raise ValidationError(
                f"profile value {value} outside [{minimum}, {maximum}]"
            )
        options = (
            {"profile_velocity_scale": self._profile_velocity_scale} if velocity else {}
        )
        encode = (
            joint_rad_s_to_profile_velocity_iq
            if velocity
            else joint_rad_s2_to_profile_accel_iq
        )
        decode = (
            profile_velocity_iq_to_joint_rad_s
            if velocity
            else profile_accel_iq_to_joint_rad_s2
        )
        data = float_to_iq24_be(
            encode(value, self._gear_ratio, self._rpm_full_scale, **options)
        )
        effective = decode(
            iq24_be_to_float(data), self._gear_ratio, self._rpm_full_scale, **options
        )
        if not velocity and effective < minimum:
            data = (int.from_bytes(data, "big", signed=True) + 1).to_bytes(
                4, "big", signed=True
            )
            effective = decode(
                iq24_be_to_float(data),
                self._gear_ratio,
                self._rpm_full_scale,
                **options,
            )
        if value > 0 and effective <= 0:
            raise ValidationError("profile value is below the IQ24 resolution")
        return data, effective

    def set_angle(self, angle: float) -> None:
        submit_targets((self._prepare_angle(angle),), enforce_age=False)

    def _prepare_angle(self, angle: float) -> PreparedTarget:
        message = can.Message(
            arbitration_id=self._id,
            is_extended_id=False,
            data=bytes([0x0A]) + self._encode_angle(angle),
        )
        return PreparedTarget(
            self,
            message,
            {"_control_angle": AngleState(angle=angle, timestamp=time.time())},
        )

    def set_velocity(self, velocity: float) -> None:
        with self._parameter_lock:
            data, effective = self._encode_profile(velocity, velocity=True)
            self._send(bytes([0x1F]) + data)
            self._control_velocity = VelocityState(
                velocity=effective, timestamp=time.time()
            )

    def set_acceleration(self, acceleration: float) -> None:
        with self._parameter_lock:
            data, effective = self._encode_profile(acceleration, velocity=False)
            self._send(bytes([0x20]) + data)
            self._control_acceleration = AccelerationState(
                acceleration=effective, timestamp=time.time()
            )

    def set_deceleration(self, deceleration: float) -> None:
        with self._parameter_lock:
            data, effective = self._encode_profile(deceleration, velocity=False)
            self._send(bytes([0x21]) + data)
            self._control_deceleration = AccelerationState(
                acceleration=effective, timestamp=time.time()
            )

    def _encode_gain(self, value: float) -> bytes:
        self._finite(value, "gain")
        if not 0 <= value <= ((1 << 31) - 1) / (1 << 24):
            raise ValidationError("gain exceeds the nonnegative signed IQ24 range")
        return float_to_iq24_be(value)

    def set_velocity_kp(self, kp: float) -> None:
        with self._parameter_lock:
            data = self._encode_gain(kp)
            self._send(bytes([0x10]) + data)
            self._velocity_kp = iq24_be_to_float(data)

    def set_velocity_ki(self, ki: float) -> None:
        with self._parameter_lock:
            data = self._encode_gain(ki)
            self._send(bytes([0x11]) + data)
            self._velocity_ki = iq24_be_to_float(data)

    def set_position_kp(self, kp: float) -> None:
        with self._parameter_lock:
            data = self._encode_gain(kp)
            self._send(bytes([0x12]) + data)
            self._position_kp = iq24_be_to_float(data)

    def read_initial_state(self, timeout_s: float = 1.0) -> None:
        for sensor in SensorType:
            # The receive handler stores the sample before waking this reader,
            # preserving the true host receive time.
            self._read_register(sensor, timeout_s)
        now = time.time()
        self._read_enabled(timeout_s)
        self._control_angle = AngleState(angle=self._angle.angle, timestamp=now)
        # No verified profile velocity/deceleration read registers in the source
        # branch. Require explicit configuration instead of guessing from feedback.
        self._control_velocity = None
        self._control_deceleration = None
        self._control_acceleration = AccelerationState(
            acceleration=profile_accel_iq_to_joint_rad_s2(
                self._read_iq24(InternalSensorType.ACCELERATION, timeout_s),
                self._gear_ratio,
                self._rpm_full_scale,
            ),
            timestamp=now,
        )
        self._position_kp = self._read_iq24(InternalSensorType.POSITION_KP, timeout_s)
        self._velocity_kp = self._read_iq24(InternalSensorType.VELOCITY_KP, timeout_s)
        self._velocity_ki = self._read_iq24(InternalSensorType.VELOCITY_KI, timeout_s)

    def has_initial_data(self) -> bool:
        return all(
            hasattr(self, a)
            for a in (
                "_angle",
                "_velocity",
                "_current",
                "_temperature",
                "_enabled",
                "_control_angle",
                "_control_velocity",
                "_control_acceleration",
                "_position_kp",
                "_velocity_kp",
                "_velocity_ki",
            )
        )

    def read_serial_number(self, timeout_s: float = 1.0) -> str:
        """Read the six-byte H75 actuator serial number as uppercase hex."""
        data = self._read_register(InternalSensorType.SERIAL_NUMBER, timeout_s)
        if len(data) < 6:
            raise StateError(
                f"{describe_motor(self._id)} SERIAL_NUMBER reply too short "
                f"({len(data)} bytes)"
            )
        return data[:6].hex().upper()

    def check_alive(self, timeout_s: float = 0.02) -> bool:
        try:
            self._read_register(InternalSensorType.HANDSHAKE, timeout_s)
            return True
        except TimeoutError:
            return False

    def start_polling(
        self,
        intervals: dict[SensorType, float],
        *,
        combined_interval_s: float | None = None,
    ) -> None:
        self._combined_active = False
        tasks = []
        # Separate a drive's three measurement requests within their periods.
        # Back-to-back IQ24 reads can lose replies even on a lightly loaded bus.
        phases = {
            SensorType.POSITION: 0.0,
            SensorType.VELOCITY: 1.0 / 3.0,
            SensorType.CURRENT: 2.0 / 3.0,
        }
        epoch = time.monotonic()
        joint_index = self._id % 10 - 1
        if combined_interval_s is not None:
            relay = self._get_relay(_COMBINED_QUERY)
            slots = active_feedback_slots(self._dispatcher)
            message = can.Message(
                arbitration_id=self._id,
                data=bytes([_COMBINED_QUERY]),
                is_extended_id=False,
            )
            warned = False

            def begin_combined(notify, deadline=None):
                nonlocal warned
                if self._stop_event.is_set():
                    return None
                received = self._combined_received_at
                if received is not None and time.monotonic() - received > (
                    _COMBINED_STALE_AFTER_S
                ):
                    if not warned:
                        logger.error("H75 motor %d lost 0x94 feedback", self._id)
                        warned = True
                else:
                    warned = False
                if deadline is not None:
                    return self._dispatcher._submit_target_frames(
                        (message,), deadline_at_s=deadline
                    )
                return self._begin_poll(relay, _COMBINED_QUERY, notify)

            task = (
                slots.query_task(self, begin_combined)
                if slots is not None
                else PeriodicTask(combined_interval_s, begin_combined)
            )
            self._combined_received_at = None
            self._combined_active = True
            try:
                self._read_register(_COMBINED_QUERY, _COMBINED_PROBE_TIMEOUT_S)
            except BaseException as error:
                self._combined_active = False
                if isinstance(error, TimeoutError):
                    raise StateError(
                        f"H75 motor {self._id}: no complete 0x94 feedback"
                    ) from error
                raise
            # All seven axes share a monotonic grid, even when their startup
            # probes finish in different rounds. Position writes do not consume
            # a query slot because they have no complete-state reply.
            epoch = time.monotonic() // task.interval_s * task.interval_s
            if slots is None:
                task.next_due = epoch + task.interval_s * max(0, joint_index) / 7
            tasks.append(task)
        for sensor_type, interval_s in intervals.items():
            sensor_type = SensorType(sensor_type)
            if combined_interval_s is not None and sensor_type in phases:
                # Use the current in 0x94 unless a higher independent rate
                # was requested. Position and velocity remain combined.
                if (
                    sensor_type != SensorType.CURRENT
                    or interval_s >= combined_interval_s
                ):
                    continue
            cmd = int(sensor_type)
            relay = self._get_relay(cmd)
            task = PeriodicTask(
                interval_s,
                lambda notify, relay=relay, cmd=cmd: self._begin_poll(
                    relay, cmd, notify
                ),
            )
            # Validate the interval before calculating its phase offset.
            # Spread the seven motors within each measurement's phase, as
            # well as the three measurements on each drive.
            phase = phases.get(sensor_type)
            if phase is None:
                task.next_due = epoch
            else:
                joint_phase = joint_index / 21.0 if 0 <= joint_index < 7 else 0.0
                task.next_due = epoch + task.interval_s * (phase + joint_phase)
            tasks.append(task)
        self._stop_event.clear()
        scheduler_for(self._dispatcher).replace(self, tasks)

    def _begin_poll(self, relay, cmd, notify):
        def send():
            message = can.Message(
                arbitration_id=self._id, data=bytes([cmd]), is_extended_id=False
            )
            submit = getattr(self._dispatcher, "_submit_target_frames", None)
            if submit is not None:
                # Preserve the actual FIFO send receipt, as for A7/P7 reads.
                # Queue waiting must not consume the drive's reply timeout.
                return submit((message,))
            return self._dispatcher.send(message)

        return relay.try_request(send, notify)

    def stop_polling(self) -> None:
        self._stop_event.set()
        self._combined_active = False
        scheduler = getattr(self._dispatcher, "_arm_periodic_scheduler", None)
        if scheduler is not None:
            scheduler.remove(self)

    def _consume_poll(self, sensor_type: SensorType, data: bytes) -> None:
        value = self._decode_sensor(sensor_type, data)
        now = time.time()
        if sensor_type in _MOTION_SENSORS:
            self._motion_feedback[sensor_type] = (value, feedback_received_at())
            if (notify := self._snapshot_received) is not None:
                notify(self)
        match sensor_type:
            case SensorType.POSITION:
                self._angle = AngleState(angle=value, timestamp=now)
            case SensorType.VELOCITY:
                self._velocity = VelocityState(velocity=value, timestamp=now)
            case SensorType.CURRENT:
                self._current = CurrentState(current=value, timestamp=now)
            case SensorType.TEMPERATURE:
                self._temperature = TemperatureState(temperature=value, timestamp=now)
