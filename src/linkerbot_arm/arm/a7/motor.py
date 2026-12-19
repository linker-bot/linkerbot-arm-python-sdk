import logging
import math
import struct
import threading
import time
from contextlib import nullcontext
from enum import Enum, IntEnum
from functools import partial

import can

from linkerbot_arm._transport.can import subscribe_motor
from linkerbot_arm._transport.reception import feedback_received_at
from linkerbot_arm._transport.targets import (
    PreparedTarget,
    TargetQueueMixin,
    active_feedback_slots,
    send_checked,
    submit_targets,
)
from linkerbot_arm.arm.common import ControlMode
from linkerbot_arm.arm.common.model import (
    AccelerationState,
    AngleState,
    TemperatureState,
    TorqueState,
    VelocityState,
)
from linkerbot_arm.comm import CANMessageDispatcher
from linkerbot_arm.enable_state import (
    JointEnableState,
    _enable_wait_lock,
    _MotorEnableFeedback,
)
from linkerbot_arm.exceptions import StateError, TimeoutError
from linkerbot_arm.feedback import JointFeedback
from linkerbot_arm.periodic import PeriodicTask, scheduler_for
from linkerbot_arm.relay import DataRelay

logger = logging.getLogger(__name__)


class SensorType(IntEnum):
    """Sensor types that support background polling."""

    POSITION = 0x06
    TORQUE = 0x03
    VELOCITY = 0x05
    TEMPERATURE = 0x5F


class InternalSensorType(IntEnum):
    ENABLED = 0x2B
    CONTROL_VELOCITY = 0x1C
    ACCELERATION = 0x1D
    POSITION_KP = 0x19
    VELOCITY_KP = 0x17
    VELOCITY_KI = 0x18
    HANDSHAKE = 0x01
    R_VERSION = HANDSHAKE
    CONTROL_MODE = 0x55


class _ControlModeValue(int, Enum):
    PP = 0x05


_COMBINED_POLL = 0x08
_ZERO_CURRENT_REFERENCE = bytes([_COMBINED_POLL]) + bytes(4)
_STARTUP_POLL_TIMEOUT_S = 0.1
_FEEDBACK_LOST_S = 0.5


_CONTROL_MODE_MAP = {
    ControlMode.PP: _ControlModeValue.PP,
}


class A7Motor(_MotorEnableFeedback):
    def __init__(self, id: int, dispatcher: CANMessageDispatcher) -> None:
        self._feedback = JointFeedback()
        self._snapshot_received = None
        # Packed position-command replies use the drive's configurable MIT
        # ranges, which can differ even between joints on the same arm.
        self._packed_ranges = None
        self._packed_received_at = None
        self._control_reply_received_at = None
        self._adaptive_hold_ready = False
        self._position_hold_mode = False
        self._id = id
        self._enable_query_lock = threading.Lock()
        self._init_enable_feedback()
        self._dispatcher = dispatcher
        # Serialize lifecycle sends through their cache update. Receipt waiters
        # can wake in any order even though physical frames use one FIFO.
        self._lifecycle_lock = threading.Lock()

        # Sensor state (populated by polling)
        self._angle: AngleState
        self._velocity: VelocityState
        self._torque: TorqueState
        self._temperature: TemperatureState

        # Control state (read at init, updated on set)
        self._enabled: bool | None
        self._control_angle: AngleState
        self._control_velocity: VelocityState
        self._control_acceleration: AccelerationState
        self._position_kp: float
        self._velocity_kp: float
        self._velocity_ki: float

        # One DataRelay per read command byte
        self._read_relays: dict[int, DataRelay[bytes]] = {}
        self._read_relays_lock = threading.Lock()

        # Polling
        self._poll_threads: list[threading.Thread] = []
        self._stop_event = threading.Event()

        subscribe_motor(dispatcher, self._on_message, id)

    @property
    def angle(self) -> AngleState:
        return self._angle

    @property
    def velocity(self) -> VelocityState:
        return self._velocity

    @property
    def torque(self) -> TorqueState:
        return self._torque

    @property
    def temperature(self) -> TemperatureState:
        return self._temperature

    @property
    def control_angle(self) -> AngleState:
        return self._control_angle

    @property
    def control_velocity(self) -> VelocityState:
        return self._control_velocity

    @property
    def control_acceleration(self) -> AccelerationState:
        return self._control_acceleration

    @property
    def enabled(self) -> bool:
        if self._enabled is None:
            raise StateError(f"Motor {self._id} enable state is unknown")
        return self._enabled

    @property
    def position_kp(self) -> float:
        return self._position_kp

    @property
    def velocity_kp(self) -> float:
        return self._velocity_kp

    @property
    def velocity_ki(self) -> float:
        return self._velocity_ki

    def _send(self, data: bytes) -> None:
        msg = can.Message(
            arbitration_id=self._id,
            data=data,
            is_extended_id=False,
        )
        self._dispatcher.send(msg)

    def _send_checked(self, data: bytes) -> None:
        send_checked(
            self._dispatcher,
            can.Message(arbitration_id=self._id, data=data, is_extended_id=False),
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
        if cmd in (_COMBINED_POLL, 0x0A):
            if len(msg.data) != 8 or self._packed_ranges is None:
                return
            data = msg.data
            p, v, t = self._packed_ranges
            angle = p[0] + ((data[1] << 8) | data[2]) * p[1]
            velocity = v[0] + ((data[3] << 4) | (data[4] >> 4)) * v[1]
            torque = t[0] + (((data[4] & 15) << 8) | data[5]) * t[1]
            received = feedback_received_at()
            now = time.time()
            self._angle = AngleState(angle=angle, timestamp=now)
            self._velocity = VelocityState(velocity=velocity, timestamp=now)
            self._torque = TorqueState(torque=torque, timestamp=now)
            self._feedback = JointFeedback(
                angle, velocity, torque, received, received, received
            )
            self._packed_received_at = received
            if (notify := self._snapshot_received) is not None:
                notify(self)
            if cmd == 0x0A:
                self._control_reply_received_at = received
            else:
                with self._read_relays_lock:
                    relay = self._read_relays.get(cmd)
                if relay is not None:
                    relay.push(bytes(data[1:]))
            return
        if cmd not in (
            InternalSensorType.HANDSHAKE,
            InternalSensorType.ENABLED,
            InternalSensorType.CONTROL_MODE,
        ):
            if len(msg.data) < 5:
                return
            value = struct.unpack_from("<f", msg.data, 1)[0]
            finite = math.isfinite(value)
            if cmd in (SensorType.POSITION, SensorType.VELOCITY, SensorType.TORQUE):
                # Invalidate a nonfinite measurement before rejecting it from
                # legacy register replies; the previous sample is no longer current.
                previous = self._feedback
                received = feedback_received_at()
                # Avoid dataclasses.replace field discovery and a dynamic
                # kwargs dict on every frame. Retain immutable snapshots and
                # the independent reception times of the other two fields.
                if cmd == SensorType.POSITION:
                    self._feedback = JointFeedback(
                        value,
                        previous.velocity,
                        previous.torque,
                        received,
                        previous.velocity_received_at,
                        previous.torque_received_at,
                    )
                elif cmd == SensorType.VELOCITY:
                    self._feedback = JointFeedback(
                        previous.angle,
                        value,
                        previous.torque,
                        previous.angle_received_at,
                        received,
                        previous.torque_received_at,
                    )
                else:
                    self._feedback = JointFeedback(
                        previous.angle,
                        previous.velocity,
                        value,
                        previous.angle_received_at,
                        previous.velocity_received_at,
                        received,
                    )
                if (notify := self._snapshot_received) is not None:
                    notify(self)
                if finite:
                    # Getter state follows validated RX even when the poll
                    # waiter has expired or the scheduler hasn't run yet.
                    now = time.time()
                    if cmd == SensorType.POSITION:
                        self._angle = AngleState(angle=value, timestamp=now)
                    elif cmd == SensorType.VELOCITY:
                        self._velocity = VelocityState(velocity=value, timestamp=now)
                    else:
                        self._torque = TorqueState(torque=value, timestamp=now)
            if not finite:
                return
        if cmd == InternalSensorType.ENABLED:
            self._publish_enable_feedback(
                JointEnableState(
                    self._id,
                    bool(msg.data[1]) if msg.data[1] in (0, 1) else None,
                    feedback_received_at(),
                    error=None if msg.data[1] in (0, 1) else "Invalid enable state",
                )
            )
        with self._read_relays_lock:
            relay = self._read_relays.get(cmd)
        if relay is not None:
            relay.push(bytes(msg.data[1:]))

    def _get_relay(self, cmd: int) -> DataRelay[bytes]:
        with self._read_relays_lock:
            relay = self._read_relays.get(cmd)
            if relay is None:
                relay = self._read_relays[cmd] = DataRelay()
            return relay

    def _read_register(self, cmd: int, timeout_s: float = 1.0) -> bytes:
        relay = self._get_relay(cmd)
        return relay.request(lambda: self._send(bytes([cmd])), timeout_s)

    def _read_register_float(self, cmd: int, timeout_s: float = 1.0) -> float:
        data = self._read_register(cmd, timeout_s)
        return struct.unpack("<f", data[:4])[0]

    def _save_params(self) -> None:
        self._send_checked(bytes([0x0D]))
        time.sleep(0.001)

    def set_control_mode(self, mode: ControlMode) -> None:
        mode_byte = _CONTROL_MODE_MAP[mode]
        self._send_checked(bytes([0x07, mode_byte]))
        self._position_hold_mode = mode == ControlMode.PP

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

    def enable(self) -> None:
        with self._lifecycle_lock:
            lock = (
                self._dispatcher._target_lock
                if isinstance(self._dispatcher, TargetQueueMixin)
                else nullcontext()
            )
            with lock:
                self._adaptive_hold_ready = False
            with self._enable_command(True):
                self._send_checked(bytes([0x2A, 0x01]))
            with lock:
                self._enabled = True
                self._adaptive_hold_ready = self._position_hold_mode

    def disable(self) -> None:
        with self._lifecycle_lock:
            lock = (
                self._dispatcher._target_lock
                if isinstance(self._dispatcher, TargetQueueMixin)
                else nullcontext()
            )
            with lock:
                # Pause admission before waiting for the FIFO stop frame. A
                # failed/late stop must not resume background target sends.
                self._adaptive_hold_ready = False
            with self._enable_command(False):
                self._send_checked(bytes([0x2A, 0x00]))
            self._enabled = False

    def calibrate_zero(self) -> None:
        self._send_checked(bytes([0x87]))
        self._save_params()

    def reset_error(self) -> None:
        self._send_checked(bytes([0xFE]))

    def set_angle(self, angle: float) -> None:
        submit_targets((self._prepare_angle(angle),), enforce_age=False)

    def _prepare_angle(self, angle: float) -> PreparedTarget:
        message = can.Message(
            arbitration_id=self._id,
            is_extended_id=False,
            data=bytes([0x0A]) + struct.pack("<f", angle),
        )
        return PreparedTarget(
            self,
            message,
            {
                "_control_angle": AngleState(angle=angle, timestamp=time.time()),
            },
        )

    def set_velocity(self, velocity: float) -> None:
        self._send_checked(bytes([0x1F]) + struct.pack("<f", velocity))
        self._control_velocity = VelocityState(velocity=velocity, timestamp=time.time())

    def set_acceleration(self, acceleration: float) -> None:
        self._send_checked(bytes([0x20]) + struct.pack("<f", acceleration))
        self._control_acceleration = AccelerationState(
            acceleration=acceleration, timestamp=time.time()
        )

    def set_deceleration(self, deceleration: float) -> None:
        self._send_checked(bytes([0x21]) + struct.pack("<f", deceleration))

    def set_velocity_kp(self, kp: float) -> None:
        self._send_checked(bytes([0x10]) + struct.pack("<f", kp))
        self._velocity_kp = kp

    def set_velocity_ki(self, ki: float) -> None:
        self._send_checked(bytes([0x11]) + struct.pack("<f", ki))
        self._velocity_ki = ki

    def set_position_kp(self, kp: float) -> None:
        self._send_checked(bytes([0x12]) + struct.pack("<f", kp))
        self._position_kp = kp

    def read_initial_state(self, timeout_s: float = 1.0) -> None:
        now = time.time()
        self._angle = AngleState(
            angle=self._read_register_float(SensorType.POSITION, timeout_s),
            timestamp=now,
        )
        self._velocity = VelocityState(
            velocity=self._read_register_float(SensorType.VELOCITY, timeout_s),
            timestamp=now,
        )
        self._torque = TorqueState(
            torque=self._read_register_float(SensorType.TORQUE, timeout_s),
            timestamp=now,
        )
        self._temperature = TemperatureState(
            temperature=self._read_register_float(SensorType.TEMPERATURE, timeout_s),
            timestamp=now,
        )
        self._enabled = bool(
            self._read_register(InternalSensorType.ENABLED, timeout_s)[0]
        )
        self._control_angle = AngleState(
            angle=self._read_register_float(SensorType.POSITION, timeout_s),
            timestamp=now,
        )
        self._control_velocity = VelocityState(
            velocity=self._read_register_float(
                InternalSensorType.CONTROL_VELOCITY, timeout_s
            ),
            timestamp=now,
        )
        self._control_acceleration = AccelerationState(
            acceleration=self._read_register_float(
                InternalSensorType.ACCELERATION, timeout_s
            ),
            timestamp=now,
        )
        self._position_kp = self._read_register_float(
            InternalSensorType.POSITION_KP, timeout_s
        )
        self._velocity_kp = self._read_register_float(
            InternalSensorType.VELOCITY_KP, timeout_s
        )
        self._velocity_ki = self._read_register_float(
            InternalSensorType.VELOCITY_KI, timeout_s
        )
        self._read_packed_ranges(min(timeout_s, 0.02))

    def _read_packed_ranges(self, timeout_s: float) -> None:
        """Read optional firmware capability without assuming factory ranges.

        Explicit float-register polling can still be used without these ranges.
                Never write or persist drive parameters here.
        """
        self._packed_ranges = None
        try:
            ranges = []
            for upper_cmd, lower_cmd, maximum in (
                (0xA8, 0xA9, 65535),
                (0xAA, 0xAB, 4095),
                (0xAC, 0xAD, 4095),
            ):
                upper = self._read_register_float(upper_cmd, timeout_s)
                lower = self._read_register_float(lower_cmd, timeout_s)
                if not (
                    math.isfinite(lower) and math.isfinite(upper) and lower < upper
                ):
                    return
                span = upper - lower
                if not math.isfinite(span):
                    return
                ranges.append((lower, span / maximum))
        except TimeoutError:
            return
        self._packed_ranges = tuple(ranges)

    def has_initial_data(self) -> bool:
        return all(
            hasattr(self, a)
            for a in (
                "_angle",
                "_velocity",
                "_torque",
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

    def read_version(self, timeout_s: float = 1.0) -> dict[str, str]:
        """Read firmware and hardware versions for A7 and P7 J1–J5 as ``major.minor`` strings."""
        data = self._read_register(InternalSensorType.R_VERSION, timeout_s)
        if len(data) < 4:
            raise StateError(
                f"motor {self._id} R_VERSION reply too short ({len(data)} bytes)"
            )
        sw_major, sw_minor, hw_major, hw_minor = data[:4]
        return {
            "firmware_version": f"{sw_major}.{sw_minor}",
            "hardware_version": f"{hw_major}.{hw_minor}",
        }

    def check_alive(self, timeout_s: float = 0.02) -> bool:
        try:
            self._read_register(InternalSensorType.HANDSHAKE, timeout_s)
            return True
        except TimeoutError:
            return False

    def _probe_current_feedback(self) -> None:
        if self._packed_ranges is None:
            # The optional constructor probe uses a short reply timeout.
            # Give the required range reads the regular startup reply budget.
            self._read_packed_ranges(_STARTUP_POLL_TIMEOUT_S)
        if self._packed_ranges is None:
            raise StateError(f"Motor {self._id}: packed ranges required for 0x08")

        def read_mode():
            return self._read_register(
                InternalSensorType.CONTROL_MODE, _STARTUP_POLL_TIMEOUT_S
            )[0]

        try:
            mode = read_mode()
            if mode != _ControlModeValue.PP:
                enabled = self._read_register(
                    InternalSensorType.ENABLED, _STARTUP_POLL_TIMEOUT_S
                )[0]
                if enabled != 0:
                    raise StateError(
                        f"Motor {self._id}: 0x08 requires PP (mode 5); "
                        f"cannot change mode {mode} while enabled"
                    )
                # Some drives boot in another mode. Prepare PP while disabled
                # without persisting it and verify before writing a reference.
                self.set_control_mode(ControlMode.PP)
                if read_mode() != _ControlModeValue.PP:
                    raise StateError(f"Motor {self._id}: did not enter PP for 0x08")
        except TimeoutError as error:
            raise StateError(f"Motor {self._id}: could not verify PP mode") from error
        try:
            self._get_relay(_COMBINED_POLL).request(
                lambda: self._send_checked(_ZERO_CURRENT_REFERENCE),
                _STARTUP_POLL_TIMEOUT_S,
            )
        except TimeoutError as error:
            raise StateError(f"Motor {self._id}: no complete 0x08 feedback") from error

    def start_polling(self, intervals: dict[SensorType, float]) -> None:
        self._start_polling(intervals, None)

    def _start_combined_polling(self, intervals: dict[SensorType, float]) -> None:
        self._start_polling(intervals, intervals[SensorType.POSITION])

    def _start_polling(
        self, intervals: dict[SensorType, float], combined_interval_s: float | None
    ) -> None:
        tasks = []
        if combined_interval_s is not None:
            slots = active_feedback_slots(self._dispatcher)
            relay = self._get_relay(_COMBINED_POLL)
            warned = False

            message = can.Message(
                arbitration_id=self._id,
                data=_ZERO_CURRENT_REFERENCE,
                is_extended_id=False,
            )

            def begin_combined(notify, deadline=None):
                nonlocal warned
                received = self._packed_received_at
                if (
                    received is not None
                    and time.monotonic() - received > _FEEDBACK_LOST_S
                ):
                    if not warned:
                        logger.error("Motor %d lost complete 0x08 feedback", self._id)
                        warned = True
                else:
                    warned = False
                if deadline is None:
                    return self._begin_poll(
                        relay, _COMBINED_POLL, combined_interval_s, notify
                    )
                last_control = self._control_reply_received_at
                if (
                    not slots.scheduled(self)
                    and last_control is not None
                    and time.monotonic() - last_control < combined_interval_s
                ):
                    return None
                # The RX decoder accepts a valid combined reply independently
                # of a relay. A lost reply cannot consume the next axis slot.
                return self._dispatcher._submit_target_frames(
                    (message,), deadline_at_s=deadline
                )

            task = (
                slots.query_task(self, begin_combined)
                if slots is not None
                else PeriodicTask(combined_interval_s, begin_combined)
            )
            self._probe_current_feedback()
            tasks.append(task)
        self._stop_event.clear()
        scheduler = scheduler_for(self._dispatcher)
        epoch = time.monotonic()
        # Distinct measurement registers on one drive can contend for reply
        # processing. Spread them within their periods, and offset the seven
        # built-in joint IDs so their register reads do not arrive in bursts.
        phases = {
            SensorType.POSITION: 0.0,
            SensorType.VELOCITY: 1.0 / 3.0,
            SensorType.TORQUE: 2.0 / 3.0,
        }
        joint_index = self._id % 10 - 1
        joint_phase = joint_index / 21.0 if 0 <= joint_index < 7 else 0.0
        if combined_interval_s is not None and slots is None:
            tasks[0].next_due = epoch + combined_interval_s * (3.0 * joint_phase)
        for sensor_type, interval_s in intervals.items():
            if combined_interval_s is not None and sensor_type in phases:
                continue
            cmd = int(sensor_type)
            relay = self._get_relay(cmd)
            consume = (
                partial(self._consume_poll, sensor_type)
                if sensor_type == SensorType.TEMPERATURE
                else None
            )
            task = PeriodicTask(
                interval_s,
                lambda notify, relay=relay, cmd=cmd, interval_s=interval_s: (
                    self._begin_poll(relay, cmd, interval_s, notify)
                ),
                consume,
            )
            if sensor_type in phases:
                task.next_due = epoch + task.interval_s * (
                    phases[sensor_type] + joint_phase
                )
            tasks.append(task)
        scheduler.replace(self, tasks)

    def _begin_poll(self, relay, cmd, interval_s, notify, *, reuse_control=True):
        # A real control reply supplies all three measurements. Reuse it for
        # one feedback period, then read sensors without resending a target.
        if reuse_control and cmd in (
            SensorType.POSITION,
            SensorType.VELOCITY,
            SensorType.TORQUE,
            _COMBINED_POLL,
        ):
            received = self._control_reply_received_at
            if received is not None and time.monotonic() - received < interval_s:
                return None

        def send():
            message = can.Message(
                arbitration_id=self._id,
                data=_ZERO_CURRENT_REFERENCE if cmd == _COMBINED_POLL else bytes([cmd]),
                is_extended_id=False,
            )
            submit = getattr(self._dispatcher, "_submit_target_frames", None)
            if submit is not None:
                return submit((message,))
            return self._dispatcher.send(message)

        return relay.try_request(send, notify)

    def stop_polling(self) -> None:
        self._stop_event.set()
        scheduler = getattr(self._dispatcher, "_arm_periodic_scheduler", None)
        if scheduler is not None:
            scheduler.remove(self)

    def _consume_poll(self, sensor_type: SensorType, data: bytes) -> None:
        received_attr = {
            SensorType.POSITION: "angle_received_at",
            SensorType.VELOCITY: "velocity_received_at",
            SensorType.TORQUE: "torque_received_at",
        }.get(sensor_type)
        if (
            received_attr is not None
            and self._packed_received_at is not None
            and getattr(self._feedback, received_attr) == self._packed_received_at
        ):
            # The RX worker has already installed a newer complete sample.
            # Consuming an older pending query must not regress legacy getters.
            return
        value = struct.unpack_from("<f", data)[0]
        now = time.time()
        match sensor_type:
            case SensorType.POSITION:
                self._angle = AngleState(angle=value, timestamp=now)
            case SensorType.VELOCITY:
                self._velocity = VelocityState(velocity=value, timestamp=now)
            case SensorType.TORQUE:
                self._torque = TorqueState(torque=value, timestamp=now)
            case SensorType.TEMPERATURE:
                self._temperature = TemperatureState(temperature=value, timestamp=now)

    def _poll_sensor(self, sensor_type: SensorType, interval_s: float) -> None:
        """Legacy private loop; normal polling uses the shared scheduler."""
        relay = self._get_relay(int(sensor_type))
        while not self._stop_event.is_set():
            try:
                data = relay.request(
                    lambda: self._send(bytes([int(sensor_type)])), interval_s
                )
                self._consume_poll(sensor_type, data)
            except TimeoutError:
                pass
            except Exception:
                logger.exception(
                    "Poll error for %s on motor %d", sensor_type.name, self._id
                )
            self._stop_event.wait(interval_s)
