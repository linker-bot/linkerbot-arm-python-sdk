"""LinkerBot arm SDK, providing the canonical linkerbot_arm import paths.

Arm exports are loaded lazily; importing the package does not load Pinocchio.
"""

from __future__ import annotations

import importlib
from typing import TYPE_CHECKING, Any

from .comm import CanInterface
from .enable_state import ArmEnableState, JointEnableState
from .exceptions import (
    CANError,
    LinkerbotError,
    StateError,
    TimeoutError,
    ValidationError,
)
from .feedback import ArmFeedback, JointFeedback
from .polling import PollingPlan
from .snapshot import ArmSnapshot

if TYPE_CHECKING:  # pragma: no cover - import-time only for static checkers
    from .arm import A7, H75, P7, A7lite, ControlMode, Pose
    from .discovery import (
        DiscoveryCandidate,
        DiscoveryConfig,
        DiscoveryError,
        DiscoveryFailure,
        DiscoveryReport,
        discover_arms,
    )

# Map every lazily-exported public name to (submodule, attribute).
# Adding a new public re-export here is the only change required to surface it
# at the top level without forcing eager import of its subpackage.
_LAZY_EXPORTS: dict[str, tuple[str, str]] = {
    "H75": ("linkerbot_arm.arm", "H75"),
    "A7": ("linkerbot_arm.arm", "A7"),
    "P7": ("linkerbot_arm.arm", "P7"),
    "A7lite": ("linkerbot_arm.arm", "A7lite"),
    "ControlMode": ("linkerbot_arm.arm", "ControlMode"),
    "DiscoveryCandidate": ("linkerbot_arm.discovery", "DiscoveryCandidate"),
    "DiscoveryConfig": ("linkerbot_arm.discovery", "DiscoveryConfig"),
    "DiscoveryError": ("linkerbot_arm.discovery", "DiscoveryError"),
    "DiscoveryFailure": ("linkerbot_arm.discovery", "DiscoveryFailure"),
    "DiscoveryReport": ("linkerbot_arm.discovery", "DiscoveryReport"),
    "discover_arms": ("linkerbot_arm.discovery", "discover_arms"),
    "Pose": ("linkerbot_arm.arm", "Pose"),
}


def __getattr__(name: str) -> Any:
    target = _LAZY_EXPORTS.get(name)
    if target is None:
        raise AttributeError(f"module 'linkerbot_arm' has no attribute {name!r}")
    module_name, attr = target
    value = getattr(importlib.import_module(module_name), attr)
    globals()[name] = value
    return value


def __dir__() -> list[str]:
    return sorted({*globals(), *_LAZY_EXPORTS})


__all__ = [  # noqa: RUF022 - preserve the original export order
    "ArmEnableState",
    "JointEnableState",
    "ArmFeedback",
    "ArmSnapshot",
    "JointFeedback",
    "PollingPlan",
    "LinkerbotError",
    "TimeoutError",
    "CANError",
    "ValidationError",
    "StateError",
    "H75",
    "A7",
    "P7",
    "A7lite",
    "Pose",
    "ControlMode",
    "CanInterface",
    "DiscoveryCandidate",
    "DiscoveryConfig",
    "DiscoveryError",
    "DiscoveryFailure",
    "DiscoveryReport",
    "discover_arms",
]
