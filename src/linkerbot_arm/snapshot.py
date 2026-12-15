"""Complete, immutable arm telemetry for cache consumers."""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass
from itertools import count
from time import monotonic

from .exceptions import ValidationError

_generations = count(1)
_bind_lock = threading.Lock()
_NUM_JOINTS = 7


@dataclass(frozen=True, slots=True)
class ArmSnapshot:
    """Latest complete seven-axis sample; missing measurements are None.

    captured_at is the oldest included reception on the host monotonic clock,
    not a firmware timestamp. Axis order and units match the arm getters.
    """

    snapshot_sequence: int
    connection_generation: int
    captured_at: float | None = None
    angles: tuple[float, ...] | None = None
    measured_speeds: tuple[float, ...] | None = None
    torques: tuple[float, ...] | None = None
    currents: tuple[float, ...] | None = None
    connected: bool = True

    def is_fresh(self, max_age_s: float, *, now: float | None = None) -> bool:
        """Check the age of the oldest measurement in this complete sample."""
        stamp = self.captured_at
        return (
            self.connected
            and stamp is not None
            and 0 <= (monotonic() if now is None else now) - stamp <= max_age_s
        )


class _SnapshotStore:
    def __init__(self, arm):
        self.changed = threading.Condition()
        self.current = ArmSnapshot(0, next(_generations))
        self.third = arm._snapshot_third_field
        self.fields = ("angle", "velocity", self.third)
        self.stamp_fields = tuple(field + "_received_at" for field in self.fields)
        self.previous = [(-math.inf,) * 3] * _NUM_JOINTS
        self.pending = [None] * _NUM_JOINTS
        self.remaining = (1 << _NUM_JOINTS) - 1
        with self.changed:
            for index, motor in enumerate(arm._motors):
                motor._snapshot_received = self._listener(index)
                self._collect(index, motor)

    def _listener(self, index):
        def received(motor):
            with self.changed:
                self._collect(index, motor)

        return received

    def _collect(self, index, motor):
        if not self.current.connected:
            return
        # Read under the same lock as the initial seed; a concurrently decoded
        # sample must never be overwritten here by an older callback.
        sample = (
            motor._snapshot_feedback() if self.third == "current" else motor._feedback
        )
        stamps = tuple(getattr(sample, field) for field in self.stamp_fields)
        bit = 1 << index
        if not all(
            stamp is not None and math.isfinite(stamp) and stamp > previous
            for stamp, previous in zip(stamps, self.previous[index])
        ):
            self.remaining |= bit
            return
        values = tuple(getattr(sample, field) for field in self.fields)
        if not all(map(math.isfinite, values)):
            self.remaining |= bit
            return
        self.pending[index] = stamps, values
        self.remaining &= ~bit
        if self.remaining:
            return

        stamps, values = zip(*self.pending)
        angles, speeds, third = map(tuple, zip(*values))
        self.current = ArmSnapshot(
            self.current.snapshot_sequence + 1,
            self.current.connection_generation,
            min(map(min, stamps)),
            angles,
            speeds,
            torques=third if self.third == "torque" else None,
            currents=third if self.third == "current" else None,
        )
        self.previous[:] = stamps
        self.remaining = (1 << _NUM_JOINTS) - 1
        self.changed.notify_all()

    def disconnect(self):
        with self.changed:
            if self.current.connected:
                self.current = ArmSnapshot(
                    self.current.snapshot_sequence + 1,
                    self.current.connection_generation,
                    connected=False,
                )
                self.changed.notify_all()

    def wait(self, previous, timeout):
        with self.changed:
            self.changed.wait_for(
                lambda: (
                    not self.current.connected
                    or self.current.connection_generation
                    != previous.connection_generation
                    or self.current.snapshot_sequence != previous.snapshot_sequence
                ),
                timeout,
            )
            return self.current


class _ArmSnapshotMixin:
    _snapshot_third_field = "torque"
    _snapshot_store = None

    def _ensure_snapshot_store(self):
        store = self._snapshot_store
        if store is None:
            with _bind_lock:
                if self._snapshot_store is None:
                    self._snapshot_store = _SnapshotStore(self)
                store = self._snapshot_store
        if self._closed or getattr(self, "_closing", False):
            store.disconnect()
        return store

    def get_snapshot(self) -> ArmSnapshot:
        """Return the last complete snapshot without sending any requests."""
        return self._ensure_snapshot_store().current

    def wait_for_snapshot(self, previous: ArmSnapshot, timeout: float) -> ArmSnapshot:
        """Wait for a new sample or disconnect; return current cache on timeout."""
        if not isinstance(previous, ArmSnapshot):
            raise ValidationError("previous must be an ArmSnapshot")
        if (
            isinstance(timeout, bool)
            or not isinstance(timeout, (int, float))
            or not 0 <= timeout <= threading.TIMEOUT_MAX
        ):
            raise ValidationError("timeout must be a finite non-negative duration")
        return self._ensure_snapshot_store().wait(previous, timeout)

    def _disconnect_snapshots(self):
        store = self._snapshot_store
        if store is not None:
            store.disconnect()
