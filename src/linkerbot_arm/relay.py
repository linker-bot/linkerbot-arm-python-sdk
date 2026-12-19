"""Thread-safe data relay: cache + blocking wait + event sink."""

import math
import threading
import time
from collections.abc import Callable
from typing import Generic, TypeVar, cast

from linkerbot_arm.enable_state import (
    _ENABLE_WAIT_SLICE_S,
    _active_enable,
    _check_enable,
)
from linkerbot_arm.exceptions import TimeoutError, ValidationError

T = TypeVar("T")

_SENTINEL = object()


class DataRelay(Generic[T]):
    """Thread-safe data relay: cache + blocking wait + event sink.

    Combines three responsibilities shared by all sensor managers:
    1. Cache the latest data value (snapshot)
    2. Blocking wait with timeout for the next value
    3. Event sink callback for streaming
    """

    def __init__(self) -> None:
        self._latest: T | None = None
        self._waiters: list[tuple[threading.Event, dict[str, object]]] = []
        self._lock = threading.Lock()
        self._request_lock = threading.Lock()
        self._sink: Callable[[T], None] | None = None
        self._notifications: dict[threading.Event, Callable[[], None]] = {}
        self._pending: _PendingRequest | None = None

    def snapshot(self) -> T | None:
        """Return the most recently pushed value, or None."""
        with self._lock:
            return self._latest

    def wait(self, timeout_s: float) -> T:
        """Block until the next push() call, or raise TimeoutError."""
        self._validate_timeout(timeout_s)
        return self._wait_for(self._register_waiter(), timeout_s)

    def request(self, send: Callable[[], object], timeout_s: float) -> T:
        """Register a waiter, send one request, then wait for its response.

        Requests on one relay are serialized; lock and reply waits share one
        monotonic budget. ``send`` must return promptly. Registering before it
        also captures synchronous replies, including a zero-timeout request.
        """
        if not callable(send):
            raise ValidationError("send must be callable")
        self._validate_timeout(timeout_s)
        deadline = time.monotonic() + timeout_s
        while True:
            _check_enable()
            budget = max(0.0, deadline - time.monotonic())
            if _active_enable.get() is not None:
                budget = min(budget, _ENABLE_WAIT_SLICE_S)
            if self._request_lock.acquire(timeout=min(budget, threading.TIMEOUT_MAX)):
                break
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    f"Request ownership not available within {timeout_s * 1000:.0f}ms"
                )
        try:
            _check_enable()
            if timeout_s > 0 and time.monotonic() >= deadline:
                raise TimeoutError(
                    f"Request ownership not available within {timeout_s * 1000:.0f}ms"
                )
            waiter = self._register_waiter()
            send_completed = False
            try:
                send()
                send_completed = True
            finally:
                if not send_completed:
                    self._discard_waiter(waiter)
            return self._wait_for(waiter, max(0.0, deadline - time.monotonic()))
        finally:
            self._request_lock.release()

    def try_request(self, send: Callable[[], object], notify: Callable[[], None]):
        """Register before send, without blocking a periodic scheduler.

        Return None when a synchronous request already owns this relay. The
        returned request must be consumed or cancelled to release ownership.
        """
        if not self._request_lock.acquire(blocking=False):
            return None
        # A scheduler never blocks on Event.wait(). Keep its result in a small
        # shared-lock slot instead of allocating an Event/Condition per poll.
        pending = _PendingRequest(self, notify)
        with self._lock:
            self._pending = pending
        try:
            pending.send_receipt = send()
        except BaseException:
            pending.cancel()
            raise
        return pending

    @staticmethod
    def _validate_timeout(timeout_s: float) -> None:
        if (
            not isinstance(timeout_s, (int, float))
            or isinstance(timeout_s, bool)
            or not math.isfinite(timeout_s)
            or timeout_s < 0
        ):
            raise ValidationError("timeout_s must be a finite, non-negative number")

    def _register_waiter(self) -> tuple[threading.Event, dict[str, object]]:
        return self._register_notified_waiter(None)

    def _register_notified_waiter(
        self, notify
    ) -> tuple[threading.Event, dict[str, object]]:
        event = threading.Event()
        result_holder: dict[str, object] = {"data": _SENTINEL}
        waiter = (event, result_holder)

        with self._lock:
            self._waiters.append(waiter)
            if notify is not None:
                self._notifications[event] = notify
        return waiter

    def _wait_for(
        self,
        waiter: tuple[threading.Event, dict[str, object]],
        timeout_s: float,
    ) -> T:
        event, result_holder = waiter
        deadline = time.monotonic() + timeout_s
        try:
            while True:
                _check_enable()
                budget = max(0.0, deadline - time.monotonic())
                if _active_enable.get() is not None:
                    budget = min(budget, _ENABLE_WAIT_SLICE_S)
                if event.wait(min(budget, threading.TIMEOUT_MAX)):
                    _check_enable()
                    if result_holder["data"] is not _SENTINEL:
                        return cast(T, result_holder["data"])
                    break
                if time.monotonic() >= deadline:
                    break
            raise TimeoutError(f"No data received within {timeout_s * 1000:.0f}ms")
        finally:
            self._discard_waiter(waiter)

    def _discard_waiter(
        self, waiter: tuple[threading.Event, dict[str, object]]
    ) -> None:
        with self._lock:
            if waiter in self._waiters:
                self._waiters.remove(waiter)
            self._notifications.pop(waiter[0], None)

    def push(self, data: T) -> None:
        """Update cache, wake all waiters, and notify sink."""
        with self._lock:
            self._latest = data
            for event, result_holder in self._waiters:
                result_holder["data"] = data
                event.set()
            self._waiters.clear()
            notifications = tuple(self._notifications.values())
            self._notifications.clear()
            pending = self._pending
            if pending is not None:
                # Detach before notifying: a second push must not overwrite
                # the first response before the scheduler consumes it.
                pending._data = data
                self._pending = None

        if pending is not None:
            pending._notify()
        for notify in notifications:
            notify()

        if self._sink is not None:
            self._sink(data)

    def set_sink(self, sink: Callable[[T], None] | None) -> None:
        """Set the event sink callback."""
        self._sink = sink


class _PendingRequest:
    __slots__ = ("_relay", "_notify", "_data", "_released", "send_receipt")

    def __init__(self, relay, notify):
        self._relay, self._notify = relay, notify
        self._data = _SENTINEL
        self._released = False
        self.send_receipt = None

    @property
    def done(self):
        with self._relay._lock:
            return self._data is not _SENTINEL

    def cancel(self):
        with self._relay._lock:
            if not self._released:
                if self._relay._pending is self:
                    self._relay._pending = None
                self._released = True
                self._relay._request_lock.release()

    def result(self):
        try:
            with self._relay._lock:
                if self._data is _SENTINEL:
                    raise TimeoutError("No data received within 0ms")
                return self._data
        finally:
            self.cancel()
