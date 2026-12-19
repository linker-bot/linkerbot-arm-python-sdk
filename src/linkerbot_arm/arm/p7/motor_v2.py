"""Driver for the V2 motor variant used at P7 J6–J7 (indices 5–6).

P7 mixes two motor variants on a single CAN bus:

* J1–J5 reuse :class:`linkerbot_arm.arm.a7.motor.A7Motor` (CMD-byte protocol,
  Profile Position mode, host-side polling for feedback).
* J6–J7 use :class:`MotorV2`. It uses a packed P-T-M frame for drive-side
  PD position tracking with optional torque feedforward. Control replies
  can supply feedback; an idle heartbeat keeps the communication watchdog
  from timing out.

:class:`MotorV2` mirrors :class:`A7Motor`'s public surface so that
:class:`linkerbot_arm.arm.p7.P7` can iterate over the mixed motor list
without ``isinstance`` branches.
"""

import logging
import math
import threading
import time
from contextlib import contextmanager, nullcontext

import can
from linkerbot_transport import SendOutcome

from linkerbot_arm._transport.can import subscribe_motor
from linkerbot_arm._transport.reception import feedback_received_at
from linkerbot_arm._transport.targets import (
    PreparedTarget,
    TargetQueueMixin,
    active_feedback_slots,
    send_checked,
    submit_targets,
)
from linkerbot_arm.arm.a7.motor import SensorType  # re-exported for parity with A7Motor
from linkerbot_arm.arm.common import ControlMode
from linkerbot_arm.arm.common._diagnostics import describe_motor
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
from linkerbot_arm.exceptions import StateError, TimeoutError
from linkerbot_arm.feedback import JointFeedback
from linkerbot_arm.periodic import PeriodicTask, _RetryAfter, scheduler_for
from linkerbot_arm.relay import DataRelay

logger = logging.getLogger(__name__)


# Quantisation ranges. The defaults below match the V2 motor's factory
# Flash configuration for the CAN COM Theta / Velocity / Kp / Kd / Torque
# MIN-MAX parameters; if a deployment changes those Flash values, the
# constants here must be updated accordingly.
_THETA_MIN, _THETA_MAX = -12.5, +12.5  # rad
_V_MIN, _V_MAX = -10.0, +10.0  # rad/s
_KP_POS_MIN, _KP_POS_MAX = 0.0, 250.0
_KD_POS_MIN, _KD_POS_MAX = 0.0, 50.0
_TORQUE_MIN, _TORQUE_MAX = -50.0, +50.0

# Default position-loop gains carried in every P-T-M control frame (including
# the first command and idle heartbeats). Field-tuned hold values; callers may
# override via set_position_kp / set_position_kd (teleop: hardware_p7.yaml
# v2_position_kp / v2_position_kd).
_DEFAULT_KP_POS = 15
_DEFAULT_KD_POS = 4

# P-T-M V_ref magnitude (rad/s). Sign follows command Δθ (same direction as
# motion). 0.0 disables velocity feedforward. Clamped to [_V_MIN, _V_MAX].
_DEFAULT_V_REF = 0.0

# Default torque feedforward (Nm) in P-T-M frames.
_DEFAULT_TORQUE_REF = 0.0

# Heartbeat: re-send a no-op control frame this often to prevent the drive's
# CAN-COM watchdog (default 1 s) from firing and dropping the drive back to
# its idle state.
_HEARTBEAT_INTERVAL_S = 0.2
_HEARTBEAT_LOCK_RETRY = _RetryAfter(0.01)

# State machine command suffixes. Each is an 8-byte CAN frame on the motor's
# own ID; the leading seven 0xFF bytes are an opaque prefix defined by the
# motor firmware, and the last byte selects the transition.
_ENTER_MOTOR_STATE = bytes([0xFF] * 7 + [0xFC])
_ENTER_REST_STATE = bytes([0xFF] * 7 + [0xFD])
_QUERY_MOTOR_STATE = bytes([0xFF] * 7 + [0xFA])
_SET_ZERO_POSITION = bytes([0xFF] * 7 + [0xFE])

# Flash parameter R/W protocol uses a separate CAN ID space:
# arbitration_id = 0x600 + motor_id. This avoids collisions with the runtime
# command/feedback traffic on the same wire.
_FLASH_REQUEST_ID_BASE = 0x600
_FLASH_FRAME_HEADER = 0x67
_FLASH_FRAME_FOOTER = 0x76
_FLASH_CMD_READ = 0x04
_FLASH_CMD_WRITE = 0x15
_FLASH_INDEX_SAVE = 0x00
_FLASH_INDEX_FIRMWARE_VERSION = 0x0A
_FLASH_INDEX_CONTROL_MODE = 0x0B
_FLASH_MODE_PTM = 2  # 0x02: Torque-Position Mixed (P-T-M)

# Feedback frame status byte values. Only 0x00..0x05 are valid.
_STATUS_REST = 0x00
_STATUS_VALID = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05}


@contextmanager
def _try_target_lock(dispatcher):
    # The joint shares its periodic worker with the V1 drives. Never wait
    # behind checked motion writes or stop/resume while holding that worker.
    if not isinstance(dispatcher, TargetQueueMixin):
        yield True
        return
    lock = dispatcher._target_lock
    acquired = lock.acquire(blocking=False)
    try:
        yield acquired
    finally:
        if acquired:
            lock.release()


def _quantize(value: float, vmin: float, vmax: float, bits: int) -> int:
    max_raw = (1 << bits) - 1
    clamped = max(vmin, min(vmax, value))
    normalized = (clamped - vmin) / (vmax - vmin)
    return int(round(normalized * max_raw))


def _dequantize(raw: int, vmin: float, vmax: float, bits: int) -> float:
    max_raw = (1 << bits) - 1
    return vmin + (raw / max_raw) * (vmax - vmin)


class MotorV2(_MotorEnableFeedback):
    """Driver for P7 J6–J7 in V2 P-T-M control mode.

    Designed to be ducktype-compatible with
    :class:`linkerbot_arm.arm.a7.motor.A7Motor`: same method names, same property
    surface, same lifecycle. :class:`linkerbot_arm.arm.p7.P7` mixes five
    :class:`A7Motor` (joints 0-4) and two :class:`MotorV2` (joints 5-6) into
    a single ``_motors`` list and treats them uniformly.

    Internal differences from A7Motor:

    - **No drive-side trajectory generator.** Every ``set_angle`` is the
      drive's instantaneous PD target (+ optional torque feedforward). Smooth
      motion requires the host to stream interpolated waypoints —
      :meth:`P7.move_j` / :meth:`P7.move_l` do this.
    - **State machine has only Rest / Motor states** (no continuous
      "enabled flag"). Transitions are via the fixed 8-byte commands
      ``_ENTER_MOTOR_STATE`` / ``_ENTER_REST_STATE`` / ``_SET_ZERO_POSITION``.
    - **Heartbeat required.** The drive auto-reverts to Rest after its
      CAN-COM watchdog (default 1 s) fires. The arm's shared periodic worker
      schedules a no-op P-T-M frame every 200 ms.
    - **Sensor data arrives unsolicited** via feedback frames (one per
      received command frame on the same ID). No polling needed.
    - **Flash Control Mode** must be P-T-M (``0x02``). :meth:`ensure_ptm_mode`
      writes and saves that value idempotently during P7 init.

    Parameters
    ----------
    id : int
        Motor CAN ID (51-67 per P7 wiring).
    dispatcher : CANMessageDispatcher
        Shared CAN bus dispatcher.
    """

    def __init__(self, id: int, dispatcher: CANMessageDispatcher) -> None:
        self._feedback = JointFeedback()
        self._snapshot_received = None
        self._id = id
        self._enable_query_lock = threading.Lock()
        self._init_enable_feedback()
        self._dispatcher = dispatcher
        # Keep lifecycle completion/cache order aligned with physical FIFO,
        # without locking out target admission or the periodic worker.
        self._lifecycle_lock = threading.Lock()

        # Sensor state (populated by feedback frames)
        self._angle: AngleState
        self._velocity: VelocityState
        self._torque: TorqueState
        self._temperature: TemperatureState
        self._fault_code: int = 0

        # Control state (cached host-side; the V2 drive does not expose its
        # own "configured" target values via standard runtime frames).
        self._enabled: bool | None = False
        self._pending_enables = 0
        self._heartbeat_ready = True
        self._control_angle: AngleState
        self._control_velocity: VelocityState
        self._control_acceleration: AccelerationState
        self._position_kp: float = _DEFAULT_KP_POS
        self._position_kd: float = _DEFAULT_KD_POS
        self._torque_ref: float = _DEFAULT_TORQUE_REF

        # Flash protocol responses (ID = 0x600 + motor_id)
        self._flash_relays: dict[int, DataRelay[bytes]] = {}
        self._flash_relays_lock = threading.Lock()

        # Heartbeat thread
        self._heartbeat_thread: threading.Thread | None = None
        self._stop_event = threading.Event()

        subscribe_motor(
            dispatcher, self._on_message, id, extra_id=_FLASH_REQUEST_ID_BASE + id
        )

    # ------------------------------------------------------------------ #
    # Properties (mirror A7Motor's surface)
    # ------------------------------------------------------------------ #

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
    def position_kd(self) -> float:
        return self._position_kd

    @property
    def velocity_kp(self) -> float:
        # P-T-M frames have no velocity-loop gains; kept for A7Motor duck-typing.
        return 0.0

    @property
    def velocity_ki(self) -> float:
        # P-T-M frames have no velocity-loop gains; kept for A7Motor duck-typing.
        return 0.0

    @property
    def fault_code(self) -> int:
        return self._fault_code

    # ------------------------------------------------------------------ #
    # Frame I/O
    # ------------------------------------------------------------------ #

    def _send_control(self, data: bytes) -> None:
        msg = can.Message(
            arbitration_id=self._id,
            data=data,
            is_extended_id=False,
        )
        send_checked(self._dispatcher, msg)

    def _send_flash(self, data: bytes) -> None:
        msg = can.Message(
            arbitration_id=_FLASH_REQUEST_ID_BASE + self._id,
            data=data,
            is_extended_id=False,
        )
        self._dispatcher.send(msg)

    def _send_flash_checked(self, data: bytes) -> None:
        send_checked(
            self._dispatcher,
            can.Message(
                arbitration_id=_FLASH_REQUEST_ID_BASE + self._id,
                data=data,
                is_extended_id=False,
            ),
        )

    def _build_ptm_frame(
        self, theta_ref: float, v_ref: float, t_ref: float | None = None
    ) -> bytes:
        """Build an 8-byte P-T-M position target with torque feedforward.

        Layout (P7 V2 protocol §6.3.2): theta_ref 16-bit BE, v_ref 12-bit,
        position Kp 12-bit, position Kd 12-bit, T_ref 12-bit, packed across
        the remaining six bytes. Every parameter is linearly quantised
        against the configured MIN/MAX range.
        """
        if t_ref is None:
            t_ref = self._torque_ref
        theta_q = _quantize(theta_ref, _THETA_MIN, _THETA_MAX, 16)
        v_q = _quantize(v_ref, _V_MIN, _V_MAX, 12)
        kp_q = _quantize(self._position_kp, _KP_POS_MIN, _KP_POS_MAX, 12)
        kd_q = _quantize(self._position_kd, _KD_POS_MIN, _KD_POS_MAX, 12)
        t_q = _quantize(t_ref, _TORQUE_MIN, _TORQUE_MAX, 12)
        return bytes(
            [
                (theta_q >> 8) & 0xFF,
                theta_q & 0xFF,
                (v_q >> 4) & 0xFF,
                ((v_q & 0x0F) << 4) | ((kp_q >> 8) & 0x0F),
                kp_q & 0xFF,
                (kd_q >> 4) & 0xFF,
                ((kd_q & 0x0F) << 4) | ((t_q >> 8) & 0x0F),
                t_q & 0xFF,
            ]
        )

    def _on_message(self, msg: can.Message) -> None:
        identifier = msg.arbitration_id
        if identifier != self._id and identifier != _FLASH_REQUEST_ID_BASE + self._id:
            return
        if (
            msg.is_extended_id
            or msg.is_remote_frame
            or msg.is_error_frame
            or msg.is_fd
            or msg.dlc != 8
            or len(msg.data) != 8
        ):
            return
        if identifier == self._id:
            self._on_feedback_frame(bytes(msg.data))
        else:
            self._on_flash_response(bytes(msg.data))

    def _on_feedback_frame(self, data: bytes) -> None:
        """Decode an 8-byte feedback frame.

        Layout: status 8-bit, position 16-bit BE, velocity 12-bit BE,
        torque 12-bit BE, fault 8-bit, temperature 8-bit.

        The status byte is one of {0x00..0x05}; frames with any other
        first byte are dropped (they could only be an echo of our own
        outbound command frame and not a real feedback).
        """
        if len(data) < 8:
            return
        status = data[0]
        if status not in _STATUS_VALID:
            return

        received = feedback_received_at()
        now = time.time()
        self._enabled = status != _STATUS_REST

        pos_raw = (data[1] << 8) | data[2]
        vel_raw = (data[3] << 4) | (data[4] >> 4)
        torque_raw = ((data[4] & 0x0F) << 8) | data[5]
        fault = data[6]
        temp = data[7]

        angle = _dequantize(pos_raw, _THETA_MIN, _THETA_MAX, 16)
        velocity = _dequantize(vel_raw, _V_MIN, _V_MAX, 12)
        torque = _dequantize(torque_raw, _TORQUE_MIN, _TORQUE_MAX, 12)
        self._angle = AngleState(angle=angle, timestamp=now)
        self._velocity = VelocityState(velocity=velocity, timestamp=now)
        self._torque = TorqueState(torque=torque, timestamp=now)
        self._temperature = TemperatureState(temperature=float(temp), timestamp=now)
        self._fault_code = fault
        self._publish_enable_feedback(
            JointEnableState(
                self._id,
                status != _STATUS_REST,
                received,
                fault,
            )
        )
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

    def _on_flash_response(self, data: bytes) -> None:
        # Response layout: <motor_id> <index> <D0> <D1> <D2> <D3> 0x00 0xFF
        if len(data) != 8 or data[6:] != b"\x00\xff":
            return
        if data[0] != (self._id & 0xFF):
            return
        with self._flash_relays_lock:
            relay = self._flash_relays.get(data[1])
        if relay is not None:
            relay.push(bytes(data[2:6]))

    # ------------------------------------------------------------------ #
    # State machine
    # ------------------------------------------------------------------ #

    def set_control_mode(self, mode: ControlMode) -> None:
        """No-op for the V2 motor; control mode is Flash-persisted.

        P7 calls this with ``ControlMode.PP`` before enable. We accept PP
        as the placeholder that maps onto this motor's P-T-M mode (ensured
        at init via :meth:`ensure_ptm_mode`).
        """
        if mode != ControlMode.PP:
            raise ValueError(
                f"MotorV2 only accepts ControlMode.PP (mapped to P-T-M); got {mode!r}"
            )

    def enable(self) -> None:
        # Sync control_angle to the current measured angle so the heartbeat
        # holds position rather than jumping to a stale target left over
        # from a prior session.
        # Skip idle heartbeats while enable waits, without holding the target
        # admission lock across physical I/O. A newly admitted explicit target
        # must survive the completion of enable.
        with self._lifecycle_lock:
            lock = (
                self._dispatcher._target_lock
                if isinstance(self._dispatcher, TargetQueueMixin)
                else nullcontext()
            )
            with lock:
                self._pending_enables += 1
                self._heartbeat_ready = False
                previous_target = getattr(self, "_control_angle", None)
            try:
                with self._enable_command(True):
                    self._send_control(_ENTER_MOTOR_STATE)
                with lock:
                    if (
                        hasattr(self, "_angle")
                        and getattr(self, "_control_angle", None) is previous_target
                    ):
                        self._control_angle = AngleState(
                            angle=self._angle.angle, timestamp=time.time()
                        )
                    self._enabled = True
                    self._heartbeat_ready = True
            finally:
                with lock:
                    self._pending_enables -= 1
                # Failure (including an in-flight timeout or interruption)
                # leaves heartbeat paused. A late enable may still reach the
                # drive; only a successful explicit enable may resume holds.

    def disable(self) -> None:
        with self._lifecycle_lock:
            with self._enable_command(False):
                self._send_control(_ENTER_REST_STATE)
            self._enabled = False

    def reset_error(self) -> None:
        # Soft faults clear by transitioning Motor → Rest. Non-clearable
        # hardware faults (codes ≥ 128) require a power cycle; we silently
        # do nothing for them (reading ``fault_code`` lets callers detect
        # this).
        with self._lifecycle_lock:
            with self._enable_command(False):
                self._send_control(_ENTER_REST_STATE)

    def calibrate_zero(self) -> None:
        self._send_control(_SET_ZERO_POSITION)
        self._save_params()

    # ------------------------------------------------------------------ #
    # Control (cached, applied on the next set_angle P-T-M frame)
    # ------------------------------------------------------------------ #

    def set_angle(self, angle: float) -> None:
        submit_targets((self._prepare_angle(angle),), enforce_age=False)

    def _prepare_angle(self, angle: float) -> PreparedTarget:
        # Preserve atomic target admission: derive feedforward from the last
        # accepted target; the control-angle cache updates only after admission.
        delta = (
            angle - self._control_angle.angle
            if hasattr(self, "_control_angle")
            else 0.0
        )
        if delta == 0.0 or _DEFAULT_V_REF == 0.0:
            v_ref = 0.0
        else:
            v_ref = max(_V_MIN, min(_V_MAX, math.copysign(_DEFAULT_V_REF, delta)))
        message = can.Message(
            arbitration_id=self._id,
            is_extended_id=False,
            data=self._build_ptm_frame(angle, v_ref),
        )
        return PreparedTarget(
            self,
            message,
            {
                "_control_angle": AngleState(angle=angle, timestamp=time.time()),
            },
        )

    def set_velocity(self, velocity: float) -> None:
        # Cache only for get_control_velocity / move_duration parity with A7.
        # P-T-M V_ref comes from _DEFAULT_V_REF in set_angle, not from here.
        self._control_velocity = VelocityState(velocity=velocity, timestamp=time.time())

    def set_acceleration(self, acceleration: float) -> None:
        # P-T-M mode has no drive-side acceleration limit; cache for callers
        # that read back ``control_acceleration``. The host-side trajectory
        # layer in :meth:`P7.move_j` is what actually shapes the motion
        # ramp.
        self._control_acceleration = AccelerationState(
            acceleration=acceleration, timestamp=time.time()
        )

    def set_deceleration(self, deceleration: float) -> None:
        # P-T-M mode has no drive-side deceleration; intentional no-op.
        # ``P7.set_accelerations`` calls both ``set_acceleration`` and
        # ``set_deceleration`` on every motor for parity with A7.
        pass

    def set_position_kp(self, kp: float) -> None:
        self._position_kp = kp

    def set_position_kd(self, kd: float) -> None:
        self._position_kd = kd

    def set_velocity_kp(self, kp: float) -> None:
        # No-op: P-T-M control frames do not carry velocity-loop Kp.
        # Kept so P7.set_velocity_kps can iterate mixed A7Motor / MotorV2.
        logger.debug(
            "Motor %d set_velocity_kp(%.4f) ignored (P-T-M has no velocity loop)",
            self._id,
            kp,
        )

    def set_velocity_ki(self, ki: float) -> None:
        # No-op: P-T-M control frames do not carry velocity-loop Ki.
        # Kept so P7.set_velocity_kis can iterate mixed A7Motor / MotorV2.
        logger.debug(
            "Motor %d set_velocity_ki(%.4f) ignored (P-T-M has no velocity loop)",
            self._id,
            ki,
        )

    def set_torque_ref(self, torque: float) -> None:
        """Cache torque feedforward (Nm) for subsequent P-T-M frames."""
        self._torque_ref = torque

    # ------------------------------------------------------------------ #
    # Init / lifecycle
    # ------------------------------------------------------------------ #

    def check_alive(self, timeout_s: float = 0.1) -> bool:
        """Probe the motor via Flash Control Mode read.

        Read-only, no motion. Returns True if the motor responds. Mode
        value is not enforced here — :meth:`ensure_ptm_mode` brings Flash
        to P-T-M during P7 init before control frames are sent.
        """
        try:
            self._read_flash_param(_FLASH_INDEX_CONTROL_MODE, timeout_s)
        except TimeoutError:
            return False
        return True

    def ensure_ptm_mode(self, timeout_s: float = 0.2) -> None:
        """Idempotently set Flash Control Mode to P-T-M (``0x02``) and save.

        Must run while the drive is in Rest and before any P-T-M control
        frames are streamed. Skips write+save when Flash already reports
        ``0x02``. Raises :class:`StateError` if the post-save readback does
        not match.
        """
        data = self._read_flash_param(_FLASH_INDEX_CONTROL_MODE, timeout_s)
        mode_value = int.from_bytes(data[:4], "little", signed=True)
        if mode_value == _FLASH_MODE_PTM:
            logger.info(
                "Motor %d Flash Control Mode already P-T-M (2); skip write",
                self._id,
            )
            return

        logger.info(
            "Motor %d Flash Control Mode = %d; writing P-T-M (2) and saving",
            self._id,
            mode_value,
        )
        # Stay in Rest during Flash erase/write (the V2 driver requires mode and
        # CAN frame layout to match before Motor State).
        self._send_control(_ENTER_REST_STATE)
        self._write_flash_param(
            _FLASH_INDEX_CONTROL_MODE,
            _FLASH_MODE_PTM.to_bytes(4, "little", signed=True),
        )
        self._save_params()

        data = self._read_flash_param(_FLASH_INDEX_CONTROL_MODE, timeout_s)
        mode_value = int.from_bytes(data[:4], "little", signed=True)
        if mode_value != _FLASH_MODE_PTM:
            raise StateError(
                f"{describe_motor(self._id)} failed to set P-T-M mode "
                f"(Flash Control Mode={mode_value}, expected {_FLASH_MODE_PTM})"
            )

    def read_initial_state(self, timeout_s: float = 1.0) -> None:
        # Sending Enter Rest State on motor_id is safe (no motion either
        # way) and triggers exactly one feedback frame which populates
        # angle / velocity / torque / temperature / enabled.
        self._send_control(_ENTER_REST_STATE)

        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if hasattr(self, "_angle"):
                break
            time.sleep(0.005)
        else:
            raise TimeoutError(
                f"{describe_motor(self._id)} did not return feedback within {timeout_s}s"
            )

        # Initialise the cached control state from the current angle so the
        # heartbeat holds position with V_ref = 0 (rigid hold) until the
        # host commands otherwise.
        now = time.time()
        self._control_angle = AngleState(angle=self._angle.angle, timestamp=now)
        self._control_velocity = VelocityState(velocity=0.0, timestamp=now)
        # Acceleration is host-side only; pick a conservative default to
        # match A7lite's defaults so ``P7.set_accelerations`` validation
        # passes if callers query before setting.
        self._control_acceleration = AccelerationState(acceleration=10.0, timestamp=now)

    def has_initial_data(self) -> bool:
        return all(
            hasattr(self, attr)
            for attr in (
                "_angle",
                "_velocity",
                "_torque",
                "_temperature",
                "_control_angle",
                "_control_velocity",
                "_control_acceleration",
            )
        )

    # ------------------------------------------------------------------ #
    # State polling and idle watchdog heartbeat
    # ------------------------------------------------------------------ #

    def _query_enable_state(self, timeout_s: float = 1.0) -> JointEnableState:
        with _enable_wait_lock(self._enable_query_lock):
            after = time.monotonic()
            self._send_control(_QUERY_MOTOR_STATE)
            deadline = time.monotonic() + timeout_s
            while True:
                sample = self._enable_feedback
                if sample is not None and sample.received_at >= after:
                    return sample
                if time.monotonic() >= deadline:
                    raise TimeoutError(
                        f"Motor {self._id}: enable state FA read timed out"
                    )
                _enable_sleep(0.001)

    def _probe_state_query(self) -> None:
        previous = self._feedback
        self._send_control(_QUERY_MOTOR_STATE)
        deadline = time.monotonic() + 0.1
        while self._feedback is previous:
            if time.monotonic() >= deadline:
                raise StateError(f"Motor {self._id}: no complete FA feedback")
            time.sleep(0.001)

    def start_polling(self, intervals: dict[SensorType, float] | None = None) -> None:
        """Fill missing feedback with state reads and retain the idle watchdog hold."""
        self._stop_event.clear()
        feedback_interval = min(
            (
                interval
                for sensor, interval in (intervals or {}).items()
                if sensor
                in (SensorType.POSITION, SensorType.VELOCITY, SensorType.TORQUE)
            ),
            default=_HEARTBEAT_INTERVAL_S,
        )
        self._feedback_interval = min(feedback_interval, _HEARTBEAT_INTERVAL_S)
        self._feedback_loss_logged = False
        task = PeriodicTask(self._feedback_interval, self._heartbeat_once)
        scheduler_for(self._dispatcher).replace(self, [task])

    def _start_planned_polling(self, interval_s: float | None) -> None:
        """Read FA if requested and keep the idle watchdog serviced."""
        self._stop_event.clear()
        self._feedback_loss_logged = False
        slots = active_feedback_slots(self._dispatcher)
        tasks = []
        if slots is not None:
            tasks.append(
                slots.query_task(
                    self,
                    lambda _notify, deadline: self._poll_complete_state(
                        slots.interval_s,
                        reuse_control=not slots.scheduled(self),
                        deadline=deadline,
                    ),
                )
            )
        extra_rate = (
            0.0
            if interval_s is None
            else 1 / interval_s - (0 if slots is None else 1 / slots.interval_s)
        )
        if extra_rate > 1e-9:
            extra_interval = 1 / extra_rate
            task = PeriodicTask(
                extra_interval, lambda _: self._poll_complete_state(extra_interval)
            )
            if slots is not None:
                task.next_due = slots.phase_for(self) + slots.interval_s / 14
            tasks.append(task)
        if interval_s is None or interval_s > _HEARTBEAT_INTERVAL_S:
            tasks.append(
                PeriodicTask(
                    _HEARTBEAT_INTERVAL_S,
                    lambda _: self._poll_complete_state(
                        _HEARTBEAT_INTERVAL_S, query=False
                    ),
                )
            )
        scheduler_for(self._dispatcher).replace(self, tasks)

    def stop_polling(self) -> None:
        self._stop_event.set()
        scheduler = getattr(self._dispatcher, "_arm_periodic_scheduler", None)
        if scheduler is not None:
            scheduler.remove(self)

    def _heartbeat_once(self, notify):
        interval = getattr(self, "_feedback_interval", _HEARTBEAT_INTERVAL_S)
        stopped = (
            isinstance(self._dispatcher, TargetQueueMixin)
            and self._dispatcher._motion_paused
        )
        if (interval < _HEARTBEAT_INTERVAL_S or stopped) and hasattr(
            self, "_control_angle"
        ):
            return self._poll_complete_state(interval)
        received = self._feedback.angle_received_at
        if received is not None and time.monotonic() - received < (
            1.5 * getattr(self, "_feedback_interval", _HEARTBEAT_INTERVAL_S)
        ):
            return
        if hasattr(self, "_control_angle"):

            def build_message():
                return can.Message(
                    arbitration_id=self._id,
                    is_extended_id=False,
                    data=self._build_ptm_frame(self._control_angle.angle, v_ref=0.0),
                )

            if isinstance(self._dispatcher, TargetQueueMixin):
                with _try_target_lock(self._dispatcher) as acquired:
                    if not acquired:
                        return _HEARTBEAT_LOCK_RETRY
                    if self._pending_enables or not self._heartbeat_ready:
                        return
                    self._dispatcher.send_heartbeat(self, build_message)
            elif not self._pending_enables and self._heartbeat_ready:
                self._dispatcher.send(build_message())

    def _poll_complete_state(
        self, interval: float, *, reuse_control=True, query=True, deadline=None
    ):
        """Read state independently of targets, retaining the idle watchdog hold."""
        now = time.monotonic()
        received = self._feedback.angle_received_at
        stale = received is not None and now - received > 0.5
        if stale and not getattr(self, "_feedback_loss_logged", False):
            logger.error("P7 motor %d lost complete state feedback", self._id)
        self._feedback_loss_logged = stale
        dispatcher = self._dispatcher
        with _try_target_lock(dispatcher) as acquired:
            if not acquired:
                return _HEARTBEAT_LOCK_RETRY if deadline is None else None
            if self._pending_enables:
                return
            last_control = None
            if isinstance(dispatcher, TargetQueueMixin):
                for name in ("_target_receipt", "_heartbeat_receipt"):
                    receipt = getattr(self, name, None)
                    if (
                        receipt is not None
                        and receipt.outcome is SendOutcome.DISPATCHED
                    ):
                        sent = receipt.result(timeout=0).completed_at_s
                        last_control = (
                            sent if last_control is None else max(last_control, sent)
                        )
            else:
                # Custom dispatchers send synchronously before committing the
                # target cache, so its timestamp remains a valid approximation.
                last_control = now - max(
                    0.0, time.time() - self._control_angle.timestamp
                )
                last_control = max(
                    last_control, getattr(self, "_direct_idle_hold_at", last_control)
                )

            stopped = (
                isinstance(dispatcher, TargetQueueMixin) and dispatcher._motion_paused
            )
            hold_allowed = (
                self._id in dispatcher._held_motor_ids
                and (self._enabled is not False or self._enable_pending)
                if stopped
                else self._heartbeat_ready and self._enabled
            )
            if hold_allowed and (
                last_control is None or now - last_control >= _HEARTBEAT_INTERVAL_S
            ):

                def hold():
                    return can.Message(
                        arbitration_id=self._id,
                        is_extended_id=False,
                        data=self._build_ptm_frame(
                            self._control_angle.angle, v_ref=0.0
                        ),
                    )

                if isinstance(dispatcher, TargetQueueMixin):
                    dispatcher.send_heartbeat(self, hold)
                else:
                    dispatcher.send(hold())
                    self._direct_idle_hold_at = now
                return

            if not query:
                return

            received = self._feedback.angle_received_at
            if (
                reuse_control
                and last_control is not None
                and now - last_control < interval
                and received is not None
                and now - received < interval
            ):
                return
            message = can.Message(
                arbitration_id=self._id, is_extended_id=False, data=_QUERY_MOTOR_STATE
            )
            if isinstance(dispatcher, TargetQueueMixin):
                pending = getattr(self, "_feedback_query_receipt", None)
                if pending is not None and not pending.done():
                    return
                self._feedback_query_receipt = dispatcher._submit_target_frames(
                    (message,), deadline_at_s=deadline
                )
            else:
                dispatcher.send(message)

    def _heartbeat_loop(self) -> None:
        """Legacy private loop; normal heartbeats use the shared scheduler."""
        while not self._stop_event.is_set():
            try:
                self._heartbeat_once(None)
            except Exception:
                logger.exception("Motor %d heartbeat failed", self._id)
            self._stop_event.wait(_HEARTBEAT_INTERVAL_S)

    # ------------------------------------------------------------------ #
    # Flash parameter R/W (ID = 0x600 + motor_id)
    # ------------------------------------------------------------------ #

    def read_version(self, timeout_s: float = 1.0) -> dict[str, str | None]:
        """Read P7 V2 Flash index 10 as a firmware version such as ``0xEF260325``."""
        data = self._read_flash_param(_FLASH_INDEX_FIRMWARE_VERSION, timeout_s)
        if len(data) < 4:
            raise StateError(
                f"motor {self._id} Firmware Version reply too short ({len(data)} bytes)"
            )
        raw = int.from_bytes(data[:4], "little", signed=False)
        return {
            "firmware_version": f"0x{raw:08X}",
            "hardware_version": None,
        }

    def _read_flash_param(self, index: int, timeout_s: float = 1.0) -> bytes:
        request = bytes(
            [
                _FLASH_FRAME_HEADER,
                index & 0xFF,
                0x00,
                0x00,
                0x00,
                0x00,
                _FLASH_CMD_READ,
                _FLASH_FRAME_FOOTER,
            ]
        )
        # Match the index as encoded on the wire; unsolicited indices never
        # allocate relays. The protocol has no transaction sequence number.
        with self._flash_relays_lock:
            relay = self._flash_relays.get(index & 0xFF)
            if relay is None:
                relay = self._flash_relays[index & 0xFF] = DataRelay()
        return relay.request(lambda: self._send_flash(request), timeout_s)

    def _write_flash_param(self, index: int, data: bytes) -> None:
        if len(data) != 4:
            raise ValueError(f"Flash param data must be 4 bytes, got {len(data)}")
        request = (
            bytes([_FLASH_FRAME_HEADER, index & 0xFF])
            + data
            + bytes([_FLASH_CMD_WRITE, _FLASH_FRAME_FOOTER])
        )
        self._send_flash_checked(request)

    def _save_params(self) -> None:
        # Save Flash uses Index = 0; the data payload is ignored.
        self._write_flash_param(_FLASH_INDEX_SAVE, bytes(4))
        # Flash erase+write may take 1-2 s; the drive is briefly
        # unresponsive during the operation, so we sleep conservatively.
        time.sleep(1.0)
