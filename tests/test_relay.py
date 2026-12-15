"""Tests for synchronous relay request coordination."""

import threading

import pytest

from linkerbot_arm.exceptions import TimeoutError
from linkerbot_arm.relay import DataRelay


def test_request_captures_response_pushed_during_send() -> None:
    relay = DataRelay[int]()

    assert relay.request(lambda: relay.push(42), 0.1) == 42


def test_request_cleans_waiter_when_send_raises() -> None:
    relay = DataRelay[int]()
    error = RuntimeError("send failed")

    def fail() -> None:
        raise error

    with pytest.raises(RuntimeError) as raised:
        relay.request(fail, 0.1)
    assert raised.value is error

    relay.push(1)
    assert relay.request(lambda: relay.push(2), 0.1) == 2


def test_request_does_not_reuse_response_after_timeout() -> None:
    relay = DataRelay[int]()

    with pytest.raises(TimeoutError):
        relay.request(lambda: None, 0.0)

    relay.push(1)
    assert relay.request(lambda: relay.push(2), 0.1) == 2


def test_request_serializes_concurrent_calls() -> None:
    relay = DataRelay[int]()
    first_sent = threading.Event()
    release_first = threading.Event()
    second_sent = threading.Event()
    results: dict[str, int] = {}

    def first_send() -> None:
        first_sent.set()
        assert release_first.wait(1.0)
        relay.push(1)

    def second_send() -> None:
        second_sent.set()
        relay.push(2)

    first = threading.Thread(
        target=lambda: results.__setitem__("first", relay.request(first_send, 1.0))
    )
    second = threading.Thread(
        target=lambda: results.__setitem__("second", relay.request(second_send, 1.0))
    )

    first.start()
    assert first_sent.wait(1.0)
    second.start()
    assert not second_sent.wait(0.05)
    release_first.set()
    first.join(timeout=1.0)
    second.join(timeout=1.0)

    assert not first.is_alive()
    assert not second.is_alive()
    assert results == {"first": 1, "second": 2}


def test_periodic_response_is_first_reply_while_snapshot_tracks_latest():
    relay = DataRelay()
    notified = []
    pending = relay.try_request(lambda: None, lambda: notified.append(True))
    relay.push(1)
    relay.push(2)
    assert pending.done and pending.result() == 1
    assert relay.snapshot() == 2 and notified == [True]
    assert relay._pending is None


def test_cancelled_periodic_request_cannot_consume_the_next_request_reply():
    relay = DataRelay()
    cancelled = relay.try_request(lambda: None, lambda: None)
    cancelled.cancel()
    current = relay.try_request(lambda: None, lambda: None)
    # A repeated cancellation must not release current's relay ownership.
    cancelled.cancel()
    relay.push(42)
    assert not cancelled.done and current.result() == 42
    assert relay._pending is None and not relay._request_lock.locked()


def test_periodic_notify_runs_outside_relay_lock_and_cancellation_is_safe():
    relay = DataRelay()
    received = []

    def notify():
        received.append(relay.snapshot())
        pending.cancel()

    pending = relay.try_request(lambda: None, notify)
    thread = threading.Thread(target=lambda: relay.push(42), daemon=True)
    thread.start()
    thread.join(1)
    assert not thread.is_alive() and received == [42]
    assert pending.result() == 42
    assert relay.request(lambda: relay.push(43), 0) == 43


def test_cancel_and_reply_race_releases_periodic_ownership_once():
    relay = DataRelay()
    for _ in range(100):
        barrier = threading.Barrier(2)
        failures = []
        pending = relay.try_request(lambda: None, lambda: None)

        def deliver():
            try:
                barrier.wait(1)
                relay.push(1)
                pending.cancel()
            except BaseException as error:
                failures.append(error)

        thread = threading.Thread(target=deliver)
        thread.start()
        barrier.wait(1)
        pending.cancel()
        thread.join(1)
        assert not thread.is_alive() and not failures
        assert relay._pending is None and not relay._request_lock.locked()
        assert relay.request(lambda: relay.push(2), 0) == 2
