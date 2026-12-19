"""Explicit discovery of arms connected through active SocketCAN links."""

from ._engine import discover_arms
from .contracts import (
    DiscoveryCandidate,
    DiscoveryConfig,
    DiscoveryError,
    DiscoveryFailure,
    DiscoveryReport,
)

__all__ = [
    "DiscoveryCandidate",
    "DiscoveryConfig",
    "DiscoveryError",
    "DiscoveryFailure",
    "DiscoveryReport",
    "discover_arms",
]
