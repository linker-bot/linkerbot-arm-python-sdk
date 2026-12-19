from __future__ import annotations

from linkerbot_arm.arm.h75.iq24 import DEFAULT_GEAR_RATIO, PROFILE_VELOCITY_SCALE
from linkerbot_arm.arm.h75.model import H75MotorConfig
from linkerbot_arm.arm.h75.motor import SensorType

NUM_JOINTS = 7

# H75 proximal joints (J1–J2) have a brake; distal joints do not.
# enable/disable only send 0xF4 to these indices.
BRAKE_JOINT_INDICES: tuple[int, ...] = (0, 1)

MIN_VELOCITY = 0.0
MAX_VELOCITY = H75MotorConfig().max_velocity

# H75 PP has no documented trapezoid accel floor. Keep a tiny positive
# minimum so 0/negative are still rejected; allow slow ramps for bench tests.
MIN_ACCELERATION = 1e-4
MAX_ACCELERATION = H75MotorConfig().max_acceleration

# H75 protocol example values are placeholders until per-joint model table is filled in.
DEFAULT_RPM_FULL_SCALE = 6000.0
DEFAULT_CURRENT_FULL_SCALE_A = 33.0

DEFAULT_COMBINED_INTERVAL_S = 1.0 / 300.0

DEFAULT_POLL_INTERVALS: dict[SensorType, float] = {
    # Explicit high-resolution IQ24 polling settings.
    # Leave headroom for up to 100 Hz position targets and configuration writes.
    SensorType.POSITION: 0.01,  # 100 Hz
    SensorType.VELOCITY: 0.01,  # 100 Hz
    SensorType.CURRENT: 0.01,  # 100 Hz
    SensorType.TEMPERATURE: 2.0,  # 0.5 Hz
}

MOVE_L_MAX_MAX_VELOCITY = 0.4
MOVE_L_DEFAULT_MAX_VELOCITY = 0.05
MOVE_L_MAX_MAX_ANGULAR_VELOCITY = 3.0
MOVE_L_DEFAULT_MAX_ANGULAR_VELOCITY = 0.3

MOVE_L_MAX_ACCELERATION = 1.0
MOVE_L_DEFAULT_ACCELERATION = 0.1
MOVE_L_MAX_ANGULAR_ACCELERATION = 1.0
MOVE_L_DEFAULT_ANGULAR_ACCELERATION = 0.1

__all__ = [
    "DEFAULT_GEAR_RATIO",
    "PROFILE_VELOCITY_SCALE",
    "NUM_JOINTS",
    "BRAKE_JOINT_INDICES",
    "MIN_VELOCITY",
    "MAX_VELOCITY",
    "MIN_ACCELERATION",
    "MAX_ACCELERATION",
    "DEFAULT_RPM_FULL_SCALE",
    "DEFAULT_CURRENT_FULL_SCALE_A",
    "DEFAULT_POLL_INTERVALS",
    "MOVE_L_MAX_MAX_VELOCITY",
    "MOVE_L_DEFAULT_MAX_VELOCITY",
    "MOVE_L_MAX_MAX_ANGULAR_VELOCITY",
    "MOVE_L_DEFAULT_MAX_ANGULAR_VELOCITY",
    "MOVE_L_MAX_ACCELERATION",
    "MOVE_L_DEFAULT_ACCELERATION",
    "MOVE_L_MAX_ANGULAR_ACCELERATION",
    "MOVE_L_DEFAULT_ANGULAR_ACCELERATION",
]
