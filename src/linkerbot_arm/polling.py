"""Feedback rates for the SDK's background polling."""

from dataclasses import dataclass
from math import isfinite

from linkerbot_arm.exceptions import ValidationError


@dataclass(frozen=True, slots=True)
class PollingPlan:
    """Requested rates in Hz; zero does not request that channel.

    A joint-state sample carries position, velocity and torque (current on
    H75). Separate channels reuse measurements carried by those replies when
    their rate suffices. Any other measurements in a reply still update the
    cache. Rates are scheduling targets, not guarantees of received samples.
    """

    joint_state_hz: float = 0.0
    current_hz: float = 0.0
    temperature_hz: float = 0.0

    def __post_init__(self) -> None:
        for name in ("joint_state_hz", "current_hz", "temperature_hz"):
            rate = getattr(self, name)
            try:
                valid = (
                    not isinstance(rate, bool)
                    and isinstance(rate, (int, float))
                    and isfinite(rate)
                    and rate >= 0
                    and (rate == 0 or isfinite(1.0 / rate))
                )
            except OverflowError:
                valid = False
            if not valid:
                raise ValidationError(f"{name} must be a finite non-negative rate")


def _validate_polling_plan(
    plan: PollingPlan, *, model: str, max_hz: int = 500, supports_current: bool = False
) -> None:
    """Validate the entire requested plan before replacing running work."""
    if not isinstance(plan, PollingPlan):
        raise TypeError("start_polling requires a PollingPlan")
    if plan.current_hz and not supports_current:
        raise ValidationError(f"{model} SDK does not support polling measured current")
    for name in ("joint_state_hz", "current_hz", "temperature_hz"):
        if getattr(plan, name) > max_hz:
            raise ValidationError(f"{model}: {name} must not exceed {max_hz} Hz")
