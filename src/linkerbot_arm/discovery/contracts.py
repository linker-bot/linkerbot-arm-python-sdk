"""Public values returned by an explicit arm discovery scan."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Literal

from linkerbot_arm.exceptions import StateError, ValidationError

if TYPE_CHECKING:
    from linkerbot_arm.arm import A7, H75, P7, A7lite

ArmSide = Literal["left", "right"]
ArmModel = Literal["a7", "a7lite", "p7", "h75"]
JOINT_IDS = {"left": tuple(range(61, 68)), "right": tuple(range(51, 58))}


class DiscoveryError(StateError):
    """The scan could not safely resolve a unique, complete arm endpoint."""


@dataclass(frozen=True, slots=True)
class DiscoveryConfig:
    """Optional SocketCAN channel filter and time limits, in seconds."""

    channels: tuple[str, ...] | None = None
    response_timeout_s: float = 0.04
    total_timeout_s: float = 15.0

    def __post_init__(self) -> None:
        channels = self.channels
        if channels is not None and (
            not isinstance(channels, tuple)
            or not channels
            or any(
                not isinstance(name, str)
                or not name.strip()
                or name != name.strip()
                or "/" in name
                or name in (".", "..")
                for name in channels
            )
            or len(set(channels)) != len(channels)
        ):
            raise ValidationError(
                "channels must contain unique SocketCAN interface names"
            )
        for field in ("response_timeout_s", "total_timeout_s"):
            value = getattr(self, field)
            if (
                isinstance(value, bool)
                or not isinstance(value, (float, int))
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValidationError(f"{field} must be finite and positive")


@dataclass(frozen=True, slots=True)
class DiscoveryFailure:
    """A diagnostic for a channel or for the scan as a whole."""

    channel: str | None
    code: str
    message: str


@dataclass(frozen=True, slots=True)
class DiscoveryCandidate:
    """Observed arm endpoint; only complete, unambiguous endpoints can connect."""

    channel: str
    side: ArmSide
    model: ArmModel | None
    joint_ids: tuple[int, ...]
    problems: tuple[str, ...] = ()

    @property
    def verified(self) -> bool:
        return (
            self.model is not None
            and self.joint_ids == JOINT_IDS[self.side]
            and not self.problems
        )

    def create_arm(
        self,
        *,
        world_frame: Literal["urdf", "maestro"] = "urdf",
        tcp_offset: list[float] | None = None,
    ) -> A7 | A7lite | P7 | H75:
        """Construct the existing SDK arm and run its normal initialization."""
        if not self.verified:
            raise DiscoveryError(f"cannot connect an unverified arm: {self!r}")
        from linkerbot_arm.arm import A7, H75, P7, A7lite

        cls = {"a7": A7, "a7lite": A7lite, "p7": P7, "h75": H75}[self.model]
        return cls(
            side=self.side,
            interface_name=self.channel,
            world_frame=world_frame,
            tcp_offset=[0.0, 0.0, 0.0] if tcp_offset is None else tcp_offset,
        )


@dataclass(frozen=True, slots=True)
class DiscoveryReport:
    """Discovery results, including incomplete candidates and link diagnostics."""

    channels: tuple[str, ...]
    candidates: tuple[DiscoveryCandidate, ...]
    failures: tuple[DiscoveryFailure, ...]
    elapsed_s: float
    complete: bool

    @property
    def verified_candidates(self) -> tuple[DiscoveryCandidate, ...]:
        return tuple(item for item in self.candidates if item.verified)

    def require_one(self, *, side: ArmSide | None = None) -> DiscoveryCandidate:
        """Select exactly one verified endpoint in the requested scope."""
        if side not in (None, "left", "right"):
            raise ValidationError("side must be 'left' or 'right'")
        failures = "; ".join(
            f"{item.channel or 'scan'}: {item.code} ({item.message})"
            for item in self.failures
        )
        if not self.complete:
            raise DiscoveryError(f"arm discovery did not complete: {failures}")
        matches = tuple(
            item for item in self.candidates if side is None or item.side == side
        )
        if len(matches) != 1 or not matches[0].verified:
            details = "; ".join(
                f"{item.channel}/{item.side}: {item.model or 'unknown'} "
                f"({', '.join(item.problems) or 'verified'})"
                for item in matches
            )
            raise DiscoveryError(
                f"expected one verified arm for side={side!r}, found {len(matches)} "
                f"on {list(self.channels)}: "
                + ("; ".join(filter(None, (details, failures))) or "no response")
            )
        return matches[0]
