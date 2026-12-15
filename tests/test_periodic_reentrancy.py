"""A task may synchronously trigger cleanup while another caller stops polling."""

import threading

import pytest

from linkerbot_arm.periodic import PeriodicScheduler, PeriodicTask
from linkerbot_arm.relay import DataRelay


@pytest.mark.parametrize("action", ["remove", "replace", "close"])
@pytest.mark.parametrize("phase", ["begin", "consume"])
def test_task_reentry_does_not_invert_external_lifecycle_lock(action, phase):
    scheduler = PeriodicScheduler()
    entered, external_locked, reentered = (threading.Event() for _ in range(3))
    failures = []
    lifecycle = threading.RLock()

    class BoundedLifecycleLock:
        """Break a regression's deadlock so a failing test leaves no workers."""

        def __enter__(self):
            if not lifecycle.acquire(timeout=1):
                failures.append("worker waited on external lifecycle lock")
                raise RuntimeError(failures[-1])
            return self

        def __exit__(self, *args):
            lifecycle.release()

    scheduler._lifecycle_lock = BoundedLifecycleLock()

    def reenter():
        entered.set()
        assert external_locked.wait(1)
        if action == "remove":
            scheduler.remove("owner")
        elif action == "replace":
            scheduler.replace("owner", [PeriodicTask(1, lambda notify: None)])
        else:
            scheduler.close()
        reentered.set()

    relay = DataRelay()

    def begin(notify):
        if phase == "begin":
            reenter()
            return None
        return relay.try_request(lambda: relay.push(b"reply"), notify)

    def consume(value):
        reenter()

    def external_stop():
        try:
            with scheduler._lifecycle_lock:
                external_locked.set()
                scheduler.remove("absent")
        except BaseException as error:
            failures.append(str(error))

    external = threading.Thread(target=external_stop)
    scheduler.replace("owner", [PeriodicTask(1, begin, consume)])
    worker = scheduler._thread
    try:
        assert entered.wait(1)
        external.start()
        assert reentered.wait(2), failures
        external.join(2)
        assert not external.is_alive()
        assert failures == []
    finally:
        if external.ident is not None:
            external.join(2)
        scheduler.close()
        worker.join(2)
    assert not worker.is_alive()
    assert not relay._request_lock.locked()


@pytest.mark.parametrize("action", ["remove", "replace", "replace_same_tasks", "close"])
@pytest.mark.parametrize("phase", ["begin", "consume"])
def test_retired_task_cannot_send_again_or_leak_a_relay(action, phase):
    scheduler = PeriodicScheduler()
    relay = DataRelay()
    retired, replacement_ran = threading.Event(), threading.Event()
    stale_calls = []
    workers = []
    registration = []

    def retire():
        workers.append(threading.current_thread())
        if action == "remove":
            scheduler.remove("owner")
        elif action in ("replace", "replace_same_tasks"):
            replacement = PeriodicTask(1, lambda notify: replacement_ran.set())
            if action == "replace_same_tasks":
                registration[:] = [replacement]
            scheduler.replace(
                "owner",
                registration if action == "replace_same_tasks" else [replacement],
            )
        else:
            scheduler.close()
        retired.set()

    def send():
        if phase == "begin":
            retire()
        else:
            relay.push(b"reply")

    def consume(value):
        retire()

    registration[:] = [
        PeriodicTask(1, lambda notify: relay.try_request(send, notify), consume),
        PeriodicTask(1, lambda notify: stale_calls.append("retired task sent")),
    ]
    scheduler.replace("owner", registration)
    try:
        assert retired.wait(1)
        if action in ("replace", "replace_same_tasks"):
            assert replacement_ran.wait(1)
    finally:
        scheduler.close()
    assert all(not worker.is_alive() for worker in workers)
    assert stale_calls == []
    assert not relay._request_lock.locked()


def test_deferred_consumer_removal_cannot_restart_an_overdue_query(monkeypatch):
    from types import SimpleNamespace

    from linkerbot_arm import periodic

    clock = [10.0]
    monkeypatch.setattr(periodic, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    scheduler = PeriodicScheduler()
    relay = DataRelay()
    starts = []

    def begin(notify):
        starts.append(clock[0])
        return relay.try_request(lambda: None, notify)

    class DelayedReply:
        def clear(self):
            pass

        def set(self):
            pass

        def wait(self, timeout):
            assert len(starts) == 1, "removed consumer restarted a query"
            clock[0] += 0.02
            relay.push(b"reply")

    scheduler._ready = DelayedReply()
    scheduler._tasks["owner"] = [
        PeriodicTask(0.01, begin, lambda value: scheduler.remove("owner"))
    ]
    scheduler._run()
    assert starts == [10.0]
    assert not relay._request_lock.locked()
