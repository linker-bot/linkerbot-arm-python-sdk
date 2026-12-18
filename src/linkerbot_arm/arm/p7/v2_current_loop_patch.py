"""Temporary P7 MotorV2 current-loop Flash patch (Id/Iq Kp/Ki).

Field units shipped with current-loop gains that left joints 5–6 oscillating
after enable. Verify Flash indices ``0x0C``–``0x0F`` before any P-T-M heartbeat
or ``enable()``. Only explicit maintenance opt-in permits write/save/readback.

These current-loop Kp/Ki are **not** the P-T-M position-loop Kp/Kd carried in
control frames.
"""

from __future__ import annotations

import logging
import os
import struct
from collections.abc import Iterable
from typing import TYPE_CHECKING

from linkerbot_arm.arm.common._diagnostics import describe_motor
from linkerbot_arm.exceptions import StateError, TimeoutError

if TYPE_CHECKING:
    from linkerbot_arm.arm.p7.motor_v2 import MotorV2

logger = logging.getLogger(__name__)

ENV_FLAG = "LINKERBOT_P7_V2_CURRENT_LOOP_PATCH"

# Flash indices → target little-endian Float32 (Motorevo current-loop gains).
_FLASH_ID_KP = 0x0C  # Id Controller Kp
_FLASH_ID_KI = 0x0D  # Id Controller Ki
_FLASH_IQ_KP = 0x0E  # Iq Controller Kp
_FLASH_IQ_KI = 0x0F  # Iq Controller Ki

_TARGET_VALUES: dict[int, float] = {
    _FLASH_ID_KP: 0.3,
    _FLASH_ID_KI: 0.01,
    _FLASH_IQ_KP: 0.3,
    _FLASH_IQ_KI: 0.01,
}

_TARGET_BYTES: dict[int, bytes] = {
    index: struct.pack("<f", value) for index, value in _TARGET_VALUES.items()
}

_PARAM_NAMES: dict[int, str] = {
    _FLASH_ID_KP: "Id Controller Kp",
    _FLASH_ID_KI: "Id Controller Ki",
    _FLASH_IQ_KP: "Iq Controller Kp",
    _FLASH_IQ_KI: "Iq Controller Ki",
}


def resolve_policy(explicit: bool | None = None) -> bool | None:
    """None verifies only, True permits writes, False skips the patch."""
    if explicit is not None:
        if not isinstance(explicit, bool):
            raise TypeError("apply_v2_current_loop_patch must be a bool or None")
        return explicit
    raw = os.environ.get(ENV_FLAG, "").strip().lower()
    if not raw:
        return None
    if raw in {"1", "true", "yes", "on"}:
        return True
    if raw in {"0", "false", "no", "off"}:
        return False
    raise ValueError(f"{ENV_FLAG} must be a boolean flag")


def _param_label(index: int) -> str:
    name = _PARAM_NAMES.get(index, "unknown")
    return f"0x{index:02X} ({name})"


def _read_param(motor: MotorV2, index: int, timeout_s: float) -> bytes:
    try:
        data = motor._read_flash_param(index, timeout_s)
    except TimeoutError as exc:
        raise TimeoutError(
            f"{describe_motor(motor._id)} current-loop patch: "
            f"timeout reading {_param_label(index)}"
        ) from exc
    if len(data) != 4:
        raise StateError(
            f"{describe_motor(motor._id)} current-loop patch: "
            f"bad read length for {_param_label(index)} "
            f"(got {len(data)} bytes, expected 4)"
        )
    return bytes(data)


def _ensure_motor(motor: MotorV2, *, timeout_s: float, allow_write: bool) -> None:
    """Verify one V2 motor's current-loop gains before any optional writes."""
    observed: dict[int, bytes] = {}
    for index in _TARGET_BYTES:
        observed[index] = _read_param(motor, index, timeout_s)

    if all(observed[index] == payload for index, payload in _TARGET_BYTES.items()):
        logger.info(
            "Motor %d current-loop Flash already at patch targets; skip write",
            motor._id,
        )
        return

    mismatches = [
        (
            index,
            struct.unpack("<f", observed[index])[0],
            _TARGET_VALUES[index],
        )
        for index in _TARGET_BYTES
        if observed[index] != _TARGET_BYTES[index]
    ]
    details = ", ".join(
        f"{_param_label(i)}={have:g}->{want:g}" for i, have, want in mismatches
    )
    if allow_write is not True:
        raise StateError(
            f"{describe_motor(motor._id)} current-loop Flash mismatch: {details}. "
            "Verify the drive configuration before opting in to maintenance "
            "with apply_v2_current_loop_patch=True."
        )
    logger.info(
        "Motor %d current-loop Flash mismatch %s; writing patch targets and saving",
        motor._id,
        details,
    )

    # Motorevo requires Rest during Flash erase/write.
    motor.disable()

    for index, payload in _TARGET_BYTES.items():
        try:
            motor._write_flash_param(index, payload)
        except Exception as exc:
            raise StateError(
                f"{describe_motor(motor._id)} current-loop patch: "
                f"write failed for {_param_label(index)}: {exc}"
            ) from exc

    try:
        motor._save_params()
    except Exception as exc:
        raise StateError(
            f"{describe_motor(motor._id)} current-loop patch: Flash save failed: {exc}"
        ) from exc

    for index, expected in _TARGET_BYTES.items():
        got = _read_param(motor, index, timeout_s)
        if got != expected:
            raise StateError(
                f"{describe_motor(motor._id)} current-loop patch: "
                f"readback mismatch for {_param_label(index)} "
                f"(got {got.hex()}, expected {expected.hex()})"
            )


def apply_v2_current_loop_patch(
    motors: Iterable[object],
    *,
    timeout_s: float = 1.0,
    allow_write: bool = False,
) -> None:
    """Verify or explicitly patch every :class:`MotorV2` in ``motors``.

    Non-V2 motors are ignored. Any read/write/readback failure raises and
    aborts the caller's init / enable path.
    """
    # Local import keeps the removable patch self-contained for deletion.
    from linkerbot_arm.arm.p7.motor_v2 import MotorV2

    for motor in motors:
        if not isinstance(motor, MotorV2):
            continue
        _ensure_motor(motor, timeout_s=timeout_s, allow_write=allow_write)
