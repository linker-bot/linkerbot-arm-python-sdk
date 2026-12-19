import struct
import threading
import time
from enum import Enum

import can

from linkerbot_arm._transport.can import subscribe_motor
from linkerbot_arm._transport.reception import feedback_received_at
from linkerbot_arm._transport.targets import (
    PreparedTarget,
    send_checked,
    submit_targets,
)
from linkerbot_arm.arm.a7_lite.consts import (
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
    _enable_sleep,
    _enable_wait_lock,
    _MotorEnableFeedback,
)
from linkerbot_arm.exceptions import StateError
from linkerbot_arm.exceptions import TimeoutError as ArmTimeoutError
from linkerbot_arm.feedback import JointFeedback
from linkerbot_arm.relay import DataRelay

_MASTER_ID = 0xFD
_REPORT_OFF = bytes.fromhex("0102030405060000")
_APP_CODE_VERSION_INDEX = 0x1003


class CommType(int, Enum):
    Type1 = 0x01  # MIT / 运控 control command
    Type2 = 0x02
    Type3 = 0x03
    Type4 = 0x04
    Type6 = 0x06
    Type17 = 0x11
    Type18 = 0x12
    Type21 = 0x15
    Type22 = 0x16
    Type24 = 0x18


def float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    """Quantize ``x`` into an unsigned integer in ``[0, 2**bits - 1]``.

    Matches the A7 Lite protocol manual ``float_to_uint`` helper used for MIT packing.
    """
    if x > x_max:
        x = x_max
    elif x < x_min:
        x = x_min
    span = x_max - x_min
    return int((x - x_min) * ((1 << bits) - 1) / span)


class A7liteMotor(_MotorEnableFeedback):
    _CONTROL_MODE_MAP = {
        ControlMode.PP: 0x01,
        ControlMode.MIT: 0x00,
        ControlMode.CSP: 0x05,
    }

    def __init__(self, id: int, dispatcher: CANMessageDispatcher) -> None:
        self._feedback = JointFeedback()
        self._snapshot_received = None
        self._type2_sample: tuple[int, float | None] = (0, None)
        self._drive_status: tuple[float, int, int] | None = None
        self._id = id
        self._enable_query_lock = threading.Lock()
        self._init_enable_feedback()
        self._dispatcher = dispatcher
        self._angle: AngleState
        self._control_angle: AngleState
        self._velocity: VelocityState
        self._control_velocity: VelocityState
        self._control_acceleration: AccelerationState
        self._torque: TorqueState
        self._temperature: TemperatureState
        self._loc_kp: float
        self._speed_kp: float
        self._speed_ki: float
        self._speed_filt_gain: float
        self._limit_spd: float
        self._mit_velocity: float | None = None
        self._mit_kp: float | None = None
        self._mit_kd: float | None = None
        self._read_relays: dict[int, DataRelay[bytes]] = {}
        self._read_relays_lock = threading.Lock()

        subscribe_motor(dispatcher, self._on_message, id, extended=True)

    @property
    def angle(self) -> AngleState:
        return self._angle

    @property
    def control_angle(self) -> AngleState:
        return self._control_angle

    @property
    def velocity(self) -> VelocityState:
        return self._velocity

    @property
    def control_velocity(self) -> VelocityState:
        return self._control_velocity

    @property
    def control_acceleration(self) -> AccelerationState:
        return self._control_acceleration

    @property
    def torque(self) -> TorqueState:
        return self._torque

    @property
    def temperature(self) -> TemperatureState:
        return self._temperature

    @property
    def loc_kp(self) -> float:
        return self._loc_kp

    @property
    def speed_kp(self) -> float:
        return self._speed_kp

    @property
    def speed_ki(self) -> float:
        return self._speed_ki

    @property
    def speed_filt_gain(self) -> float:
        return self._speed_filt_gain

    @property
    def limit_spd(self) -> float:
        return self._limit_spd

    @property
    def mit_velocity(self) -> float | None:
        """Last Type1 MIT desired velocity, or ``None`` if never commanded."""
        return self._mit_velocity

    @property
    def mit_kp(self) -> float | None:
        """Last Type1 MIT position gain, or ``None`` if never commanded."""
        return self._mit_kp

    @property
    def mit_kd(self) -> float | None:
        """Last Type1 MIT velocity gain, or ``None`` if never commanded."""
        return self._mit_kd

    def _generate_arbitration_id(self, comm_type: CommType) -> int:
        motor_id_part = self._id & 0xFF
        master_id_part = _MASTER_ID << 8
        comm_type_part = (comm_type & 0x1F) << 24
        return motor_id_part | master_id_part | comm_type_part

    def _send(self, comm_type: CommType, data: bytes) -> None:
        msg = can.Message(
            arbitration_id=self._generate_arbitration_id(comm_type),
            data=data,
            is_extended_id=True,
        )
        self._dispatcher.send(msg)

    def _send_checked(self, comm_type: CommType, data: bytes) -> None:
        send_checked(
            self._dispatcher,
            can.Message(
                arbitration_id=self._generate_arbitration_id(comm_type),
                data=data,
                is_extended_id=True,
            ),
        )

    def set_control_mode(self, mode: ControlMode) -> None:
        self._write_register_u32(0x7005, self._CONTROL_MODE_MAP[mode])

    def _read_run_mode(self) -> int:
        try:
            return self._read_register(0x7005, timeout_s=0.1)[0]
        except TimeoutError as error:
            raise ArmTimeoutError(
                f"Motor {self._id} run_mode read timed out"
            ) from error

    def _query_drive_state(self, timeout_s: float = 0.1) -> tuple[bool, int]:
        """Read a new status using the same report-OFF request as polling."""
        after = time.monotonic()
        previous = self._drive_status
        self._send_checked(CommType.Type24, _REPORT_OFF)
        deadline = time.monotonic() + timeout_s
        while True:
            sample = self._drive_status
            # A new report can share a timestamp with the cached report.
            if sample is not None and sample is not previous and sample[0] >= after:
                _, state, fault = sample
                if state not in (0, 2):
                    raise StateError(
                        f"Motor {self._id} drive state {state} is not stopped or enabled"
                    )
                return state == 2, fault
            if time.monotonic() >= deadline:
                raise ArmTimeoutError(f"Motor {self._id} drive state read timed out")
            _enable_sleep(0.001)

    def _query_enable_state(self, timeout_s: float = 1.0) -> JointEnableState:
        # Observing enable must never change the active-report configuration.
        # Use a fresh report from the existing stream or wait for its next frame.
        deadline = time.monotonic() + timeout_s
        while True:
            sample = self._enable_feedback
            if sample is not None:
                if sample.is_fresh():
                    return sample
                if (
                    sample.enabled is None
                    and time.monotonic() - sample.received_at <= 0.5
                ):
                    return sample
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise ArmTimeoutError(f"Motor {self._id} has no current enable report")
            _enable_sleep(min(0.001, remaining))

    def _query_enable_after_command(self, timeout_s: float) -> JointEnableState:
        with _enable_wait_lock(self._enable_query_lock):
            after = time.monotonic()
            previous = self._enable_feedback
            self._query_drive_state(timeout_s)
            sample = self._enable_feedback
            if sample is None or sample is previous or sample.received_at < after:
                raise StateError(f"Motor {self._id} has no fresh enable feedback")
            return sample

    def _confirm_drive_state(self, enabled: bool, *, fault_free: bool = False) -> None:
        # Type2 frames aren't tagged with their originating request. If a
        # queued poll observed the transition too early, re-read once without
        # repeating the actuator command.
        for attempt in range(2):
            try:
                actual, fault = self._query_drive_state()
            except ArmTimeoutError:
                if attempt == 0:
                    continue
                raise
            if actual == enabled and (not fault_free or not fault):
                return
        expected = "enabled" if enabled else "stopped"
        raise StateError(
            f"Motor {self._id} did not confirm {expected} (fault 0x{fault:02X})"
        )

    def enable(self) -> None:
        with self._enable_command(True):
            self._send_checked(CommType.Type3, bytes(8))

    def disable(self) -> None:
        with self._enable_command(False):
            self._send_checked(CommType.Type4, bytes(8))
        self._enabled = False

    def calibrate_zero(self) -> None:
        self._send_checked(CommType.Type6, b"\x01" + bytes(7))
        self._save_params()
        time.sleep(0.001)

    def reset_error(self) -> None:
        with self._enable_command(False):
            self._send_checked(CommType.Type4, b"\x01" + bytes(7))

    def set_angle(self, angle: float) -> None:
        submit_targets((self._prepare_angle(angle),), enforce_age=False)

    def _prepare_angle(self, angle: float) -> PreparedTarget:
        message = can.Message(
            arbitration_id=self._generate_arbitration_id(CommType.Type18),
            is_extended_id=True,
            data=struct.pack("<HHf", 0x7016, 0, angle),
        )
        return PreparedTarget(
            self,
            message,
            {
                "_control_angle": AngleState(angle=angle, timestamp=time.time()),
            },
        )

    def set_limit_spd(self, limit_spd: float) -> None:
        """CSP velocity limit (``0x7017``), rad/s."""
        self._write_register_float(0x7017, limit_spd)
        self._limit_spd = limit_spd

    def set_velocity(self, velocity: float) -> None:
        self._write_register_float(0x7024, velocity)
        self._control_velocity = VelocityState(velocity=velocity, timestamp=time.time())

    def set_acceleration(self, acceleration: float) -> None:
        self._write_register_float(0x7025, acceleration)
        self._control_acceleration = AccelerationState(
            acceleration=acceleration, timestamp=time.time()
        )

    def set_mit(
        self,
        position: float,
        velocity: float,
        kp: float,
        kd: float,
        torque: float = 0.0,
    ) -> None:
        """Send one A7 Lite extended-frame MIT / 运控 command (comm type 1).

        Control law: ``t_ref = kd*(v_des-v) + kp*(p_des-p) + t_ff``.

        Torque feed-forward is packed into CAN ID bits 23..8; ``p/v/kp/kd``
        occupy the 8-byte data field (big-endian uint16 each).
        """
        submit_targets(
            (self._prepare_mit(position, velocity, kp, kd, torque),), enforce_age=False
        )

    def _prepare_mit(self, position, velocity, kp, kd, torque=0.0) -> PreparedTarget:
        p_u = float_to_uint(position, MIT_P_MIN, MIT_P_MAX, 16)
        v_u = float_to_uint(velocity, MIT_V_MIN, MIT_V_MAX, 16)
        kp_u = float_to_uint(kp, MIT_KP_MIN, MIT_KP_MAX, 16)
        kd_u = float_to_uint(kd, MIT_KD_MIN, MIT_KD_MAX, 16)
        t_u = float_to_uint(torque, MIT_T_MIN, MIT_T_MAX, 16)

        arbitration_id = (
            ((CommType.Type1 & 0x1F) << 24) | ((t_u & 0xFFFF) << 8) | (self._id & 0xFF)
        )
        data = struct.pack(">HHHH", p_u, v_u, kp_u, kd_u)
        msg = can.Message(
            arbitration_id=arbitration_id,
            data=data,
            is_extended_id=True,
        )
        return PreparedTarget(
            self,
            msg,
            {
                "_control_angle": AngleState(angle=position, timestamp=time.time()),
                "_mit_velocity": velocity,
                "_mit_kp": kp,
                "_mit_kd": kd,
            },
        )

    def set_position_kp(self, kp: float) -> None:
        self._write_register_float(0x701E, kp)
        self._loc_kp = kp

    def set_velocity_kp(self, kp: float) -> None:
        self._write_register_float(0x701F, kp)
        self._speed_kp = kp

    def set_velicity_ki(self, ki: float) -> None:
        self._write_register_float(0x7020, ki)
        self._speed_ki = ki

    def set_velocity_filt_gain(self, gain: float) -> None:
        self._write_register_float(0x7021, gain)
        self._speed_filt_gain = gain

    def has_reporting_data(self) -> bool:
        return all(
            hasattr(self, attr)
            for attr in ("_angle", "_velocity", "_torque", "_temperature")
        )

    def start_reporting(self) -> None:
        self._send_checked(CommType.Type24, b"\x01\x02\x03\x04\x05\x06\x01\x00")

    def _write_register(self, register: int, value: bytes) -> None:
        self._send_checked(CommType.Type18, struct.pack("<HH", register, 0) + value)

    def _write_register_float(self, register: int, value: float) -> None:
        self._write_register(register, struct.pack("<f", value))

    def _write_register_u32(self, register: int, value: int) -> None:
        self._write_register(register, struct.pack("<I", value))

    def _read_register(self, register: int, timeout_s: float = 1.0) -> bytes:
        # One relay per address prevents a late reply to another register from
        # completing this read. Same-address reads retain DataRelay serialization.
        with self._read_relays_lock:
            relay = self._read_relays.get(register)
            if relay is None:
                relay = self._read_relays[register] = DataRelay()
        return relay.request(
            lambda: self._send(
                CommType.Type17, struct.pack("<HH", register, 0) + bytes(4)
            ),
            timeout_s,
        )

    def _read_register_float(self, register: int, timeout_s: float = 1.0) -> float:
        data = self._read_register(register, timeout_s)
        return struct.unpack("<f", data)[0]

    def _save_params(self) -> None:
        self._send_checked(CommType.Type22, b"\x01\x02\x03\x04\x05\x06\x07\x08")

    def read_version(self, timeout_s: float = 1.0) -> dict[str, str | None]:
        """Read A7 Lite AppCodeVersion (Type17, index ``0x1003``) as ``a.b.c.d``."""
        data = self._read_register(_APP_CODE_VERSION_INDEX, timeout_s)
        if len(data) < 4:
            raise StateError(
                f"motor {self._id} AppCodeVersion reply too short ({len(data)} bytes)"
            )
        a, b, c, d = data[:4]
        return {
            "firmware_version": f"{a}.{b}.{c}.{d}",
            "hardware_version": None,
        }

    def check_alive(self, timeout_s: float = 0.02) -> bool:
        """Check if the motor responds on the CAN bus."""
        try:
            self._read_register(0x7016, timeout_s)
            return True
        except TimeoutError:
            return False

    def read_initial_state(self, timeout_s: float = 1.0) -> None:
        now = time.time()
        self._control_angle = AngleState(
            angle=self._read_register_float(0x7016, timeout_s), timestamp=now
        )
        self._control_velocity = VelocityState(
            velocity=self._read_register_float(0x7024, timeout_s), timestamp=now
        )
        self._control_acceleration = AccelerationState(
            acceleration=self._read_register_float(0x7025, timeout_s), timestamp=now
        )
        self._loc_kp = self._read_register_float(0x701E, timeout_s)
        self._speed_kp = self._read_register_float(0x701F, timeout_s)
        self._speed_ki = self._read_register_float(0x7020, timeout_s)
        self._speed_filt_gain = self._read_register_float(0x7021, timeout_s)
        self._limit_spd = self._read_register_float(0x7017, timeout_s)

    def _on_message(self, msg: can.Message) -> None:
        arb_id = msg.arbitration_id
        # Legacy/custom adapters can still broadcast to every motor.
        if ((arb_id >> 8) & 0xFF) != self._id:
            return
        if (
            not msg.is_extended_id
            or msg.is_remote_frame
            or msg.is_error_frame
            or msg.is_fd
            or msg.dlc != 8
            or len(msg.data) != 8
        ):
            return
        comm_type = (arb_id >> 24) & 0x1F

        if comm_type == CommType.Type17:
            status = (arb_id >> 16) & 0xFF
            if status == 0x00 and (arb_id & 0xFF) == _MASTER_ID:
                register = struct.unpack_from("<H", msg.data)[0]
                with self._read_relays_lock:
                    relay = self._read_relays.get(register)
                if relay is not None:
                    relay.push(bytes(msg.data[4:8]))
            return

        if comm_type not in (CommType.Type2, CommType.Type24):
            return
        if comm_type == CommType.Type2 and (arb_id & 0xFF) != _MASTER_ID:
            return

        state = (arb_id >> 22) & 3
        self._enabled = state == 2
        self._fault_code = (arb_id >> 16) & 63
        received = feedback_received_at()
        now = time.time()
        raw_angle, raw_velocity, raw_torque, raw_temp = struct.unpack(">HHHH", msg.data)

        angle = raw_angle / 65535.0 * 25.14 - 12.57
        velocity = raw_velocity / 65535.0 * 66.0 - 33.0
        torque = raw_torque / 65535.0 * 28.0 - 14.0
        self._angle = AngleState(angle=angle, timestamp=now)
        self._velocity = VelocityState(velocity=velocity, timestamp=now)
        self._torque = TorqueState(torque=torque, timestamp=now)
        self._temperature = TemperatureState(temperature=raw_temp / 10.0, timestamp=now)
        # Publish one immutable frame after every component has been decoded.
        self._feedback = JointFeedback(
            angle=angle,
            velocity=velocity,
            torque=torque,
            angle_received_at=received,
            velocity_received_at=received,
            torque_received_at=received,
        )
        if (notify := self._snapshot_received) is not None:
            notify(self)
        if comm_type == CommType.Type2:
            # Publish the sequence and receive time together for the poll worker.
            self._type2_sample = (self._type2_sample[0] + 1, received)
        if (arb_id & 0xFF) == _MASTER_ID:
            self._publish_enable_feedback(
                JointEnableState(
                    self._id,
                    state == 2 if state in (0, 2) else None,
                    received,
                    self._fault_code,
                    None if state in (0, 2) else f"Unsupported drive state {state}",
                )
            )
            self._drive_status = (received, state, self._fault_code)
