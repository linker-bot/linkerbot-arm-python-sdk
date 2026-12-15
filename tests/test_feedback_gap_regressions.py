"""A late CAN reply or a busy motion lock must not enlarge feedback gaps."""

import struct
import threading
from types import SimpleNamespace

import can
import pytest
from linkerbot_transport import SendReceipt

from linkerbot_arm import periodic
from linkerbot_arm.arm.a7.motor import A7Motor
from linkerbot_arm.arm.common.model import AngleState
from linkerbot_arm.arm.h75.iq24 import float_to_iq24_be
from linkerbot_arm.arm.h75.motor import H75Motor
from linkerbot_arm.arm.p7.motor_v2 import MotorV2
from tests.test_motion_batches import QueuedDispatcher


@pytest.mark.parametrize(
    ("motor_class", "payload", "expected"),
    [
        (A7Motor, struct.pack("<f", 0.5), 0.5),
        (H75Motor, float_to_iq24_be(1.0), 0.062831853),
    ],
)
def test_late_register_reply_updates_position_without_waiter(
    motor_class, payload, expected
):
    with QueuedConnection() as dispatcher:
        motor = motor_class(61, dispatcher)
        motor._angle = AngleState(angle=0.0, timestamp=0.0)
        relay = motor._get_relay(6)
        pending = relay.try_request(lambda: None, lambda: None)
        pending.cancel()  # The response arrives just after the scheduler times out.
        motor._on_message(
            can.Message(arbitration_id=61, is_extended_id=False, data=b"\x06" + payload)
        )
        assert motor.angle.angle == pytest.approx(expected)


class QueuedConnection:
    def __enter__(self):
        self.dispatcher = QueuedDispatcher()
        return self.dispatcher

    def __exit__(self, *_):
        self.dispatcher._tx.close()


@pytest.mark.parametrize("interval", [0.0025, 0.2])
def test_p7_motion_lock_does_not_block_other_joints(interval):
    with QueuedConnection() as dispatcher:
        motor = MotorV2(66, dispatcher)
        motor._control_angle = AngleState(angle=0.0, timestamp=0.0)
        motor._feedback_interval = interval
        unrelated_tick = threading.Event()
        scheduler = periodic.PeriodicScheduler()
        try:
            with dispatcher._target_lock:
                scheduler.replace(
                    motor,
                    [
                        periodic.PeriodicTask(interval, motor._heartbeat_once),
                        periodic.PeriodicTask(interval, lambda _: unrelated_tick.set()),
                    ],
                )
                assert unrelated_tick.wait(0.2)
                assert dispatcher._tx.get_health().pending_total == 0
        finally:
            scheduler.close()


def test_send_only_poll_does_not_wait_a_second_full_period(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(periodic, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    scheduler = periodic.PeriodicScheduler()

    class NoBlockingReceipt(SendReceipt):
        def result(self, timeout=None):
            assert self.done(), "periodic worker blocked on a send receipt"
            return super().result(timeout)

    previous = NoBlockingReceipt(monotonic=lambda: clock[0])
    starts = []
    notifications = []

    def begin(_):
        starts.append(clock[0])
        return previous if len(starts) == 1 else None

    scheduler._tasks["lite"] = [periodic.PeriodicTask(0.0025, begin)]

    class ClockEvent:
        def clear(self):
            pass

        def set(self):
            notifications.append(clock[0])

        def wait(self, timeout):
            assert timeout > 0
            if not previous.done() and clock[0] >= 10.00249:
                # FIFO completes 0.2 ms after the next poll was due.
                clock[0] = 10.0027
                previous._dispatch()
                assert notifications == [10.0027]
            else:
                clock[0] += timeout
            if len(starts) == 3:
                scheduler._tasks.clear()

    scheduler._ready = ClockEvent()
    scheduler._run()
    assert starts == pytest.approx([10.0, 10.0027, 10.0052])
