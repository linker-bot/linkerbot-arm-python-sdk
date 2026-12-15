"""Default complete-frame scheduler and unsupported-firmware errors."""

import time
from concurrent.futures import Future
from threading import Event, Thread
from types import SimpleNamespace

import can
import pytest

from linkerbot_arm import A7lite, PollingPlan, StateError, ValidationError
from linkerbot_arm._transport import feedback_slots
from linkerbot_arm.arm.a7_lite import a7_lite as lite_module
from linkerbot_arm.periodic import scheduler_for
from tests.test_motion_batches import make_arm
from tests.test_stop_resume import Dispatcher


class ReportingDispatcher(Dispatcher):
    def __init__(self, respond=True, reply_type=2, destination=0xFD, first_only=False):
        self.callbacks = []
        self.respond = respond
        self.first_only = first_only
        self.off_requests = set()
        self.control_replies = set()
        self.reply_type = reply_type
        self.destination = destination
        super().__init__()

    def subscribe(self, callback):
        self.callbacks.append(callback)

    def dispatch(self, message):
        result = super().dispatch(message)
        kind = message.arbitration_id >> 24
        mid = message.arbitration_id & 255
        if self.respond and kind == 24:
            if bytes(message.data)[6] == 0:
                if self.first_only and mid in self.off_requests:
                    return result
                self.off_requests.add(mid)
            self.reply(mid)
        elif kind == 18 and mid in self.control_replies:
            self.reply(mid)
        return result

    def reply(self, mid):
        reply = can.Message(
            arbitration_id=(self.reply_type << 24) | (mid << 8) | self.destination,
            data=bytes.fromhex("800080008000012c"),
            is_extended_id=True,
        )
        for callback in self.callbacks:
            callback(reply)


@pytest.mark.parametrize("bad", [-1, 401, float("nan"), float("inf"), True])
def test_invalid_rate_is_rejected_before_any_change(bad):
    d = ReportingDispatcher()
    arm = make_arm(A7lite, d)
    arm._closed = False
    try:
        with pytest.raises(ValidationError):
            arm.start_polling(PollingPlan(joint_state_hz=bad))
        assert not d.sent
    finally:
        d._tx.close()


def test_complete_state_polling_stops_without_enabling_reports():
    d = ReportingDispatcher()
    arm = make_arm(A7lite, d)
    arm._closed = False
    try:
        arm.start_polling(PollingPlan(joint_state_hz=300))
        deadline = time.monotonic() + 1
        while len(d.sent) < 35 and time.monotonic() < deadline:
            time.sleep(0.001)
        assert len(d.sent) >= 35
        assert all(m._feedback.angle_received_at is not None for m in arm._motors)
        assert arm._read_feedback().is_fresh(0.5)
        worker = scheduler_for(d)._thread
        arm.stop_polling()
        assert not worker.is_alive()
        assert all(bytes(m.data)[6] == 0 for m in d.sent)
        count = len(d.sent)
        time.sleep(0.02)
        assert len(d.sent) == count
    finally:
        arm.stop_polling()
        d._tx.close()


@pytest.fixture
def manual_polling(monkeypatch):
    # Exercise reply attribution for direct (non-slotted) control, which
    # still mixes with Type24 queries during planned motion/custom polling.
    monkeypatch.setattr(lite_module, "start_feedback_slots", lambda *_: None)
    tasks = []
    scheduler = SimpleNamespace(
        replace=lambda owner, new: tasks.extend(new), remove=lambda owner: tasks.clear()
    )
    monkeypatch.setattr(lite_module, "scheduler_for", lambda dispatcher: scheduler)
    dispatcher = ReportingDispatcher()
    arm = make_arm(A7lite, dispatcher)
    arm._closed = False

    def poll():
        before = len(dispatcher.sent)
        for task in tasks:
            receipt = task.begin(None)
            if receipt is not None:
                receipt.result(timeout=1)
        frames = dispatcher.sent[before:]
        assert all(frame.arbitration_id >> 24 == 24 for frame in frames)
        return [frame.arbitration_id & 255 for frame in frames]

    try:
        arm.start_polling(PollingPlan(joint_state_hz=10))
        yield arm, dispatcher, poll
    finally:
        arm.stop_polling()
        dispatcher._tx.close()


def test_real_control_reply_replaces_only_its_axis_and_only_once(manual_polling):
    arm, dispatcher, poll = manual_polling
    ids = list(range(51, 58))
    assert poll() == ids

    dispatcher.control_replies.add(51)
    arm._set_angles([0.0] * 7)
    arm._motors[0]._target_receipt.result(timeout=1)
    assert poll() == ids[1:]
    assert poll() == ids
    assert poll() == ids
    dispatcher.control_replies.update(ids)
    arm._set_angles([0.0] * 7)
    arm._motors[0]._target_receipt.result(timeout=1)
    assert poll() == []  # all seven already have an extra fresh response
    assert poll() == ids


def test_missing_query_does_not_hide_missing_feedback_or_reuse_late_poll(
    manual_polling,
):
    arm, dispatcher, poll = manual_polling
    ids = list(range(51, 58))
    assert poll() == ids
    dispatcher.respond = False
    assert poll() == ids

    arm._set_angles([0.0] * 7)
    arm._motors[0]._target_receipt.result(timeout=1)
    dispatcher.reply(51)  # only the late reply to the earlier query
    assert poll() == ids
    assert poll() == ids


def test_stale_control_reply_does_not_replace_a_query(manual_polling, monkeypatch):
    arm, dispatcher, poll = manual_polling
    ids = list(range(51, 58))
    assert poll() == ids
    arm._set_angles([0.0] * 7)
    arm._motors[0]._target_receipt.result(timeout=1)
    dispatcher.reply(51)
    monkeypatch.setattr(
        lite_module, "time", SimpleNamespace(monotonic=lambda: time.monotonic() + 0.2)
    )
    assert poll() == ids


def test_missing_slotted_type2_does_not_update_cache_and_next_slot_queries(monkeypatch):
    tasks = {}
    queued = Event()
    scheduler = SimpleNamespace(
        replace=lambda owner, new: tasks.update({owner: new}),
        remove=lambda owner: tasks.pop(owner, None),
        wake=queued.set,
    )
    # Keep the synthetic deadlines ahead of the transport's real clock.
    clock = SimpleNamespace(now=time.monotonic() + 10.0)

    class ManualAdmission(Future):
        def result(self, timeout=None):
            return super().result(timeout=1)

    position_plan = feedback_slots._PositionPlan
    monkeypatch.setattr(
        feedback_slots,
        "_PositionPlan",
        lambda *args: position_plan(*args, admission=ManualAdmission()),
    )
    monkeypatch.setattr(feedback_slots, "scheduler_for", lambda _: scheduler)
    monkeypatch.setattr(
        feedback_slots, "time", SimpleNamespace(monotonic=lambda: clock.now)
    )
    monkeypatch.setattr(lite_module, "scheduler_for", lambda _: scheduler)
    dispatcher = ReportingDispatcher()
    arm = make_arm(A7lite, dispatcher)
    arm._closed = False
    worker = None
    try:
        arm.start_polling(PollingPlan(joint_state_hz=400))
        slots = dispatcher._feedback_slots
        motors = arm._motors
        old_samples = [motor._type2_sample for motor in motors]
        dispatcher.respond = False
        clock.now += 0.0001
        errors = []

        def submit():
            try:
                arm._set_angles([0.0] * 7)
            except Exception as error:
                errors.append(error)

        worker = Thread(target=submit)
        worker.start()
        assert queued.wait(1)
        for axis, motor in enumerate(motors):
            clock.now = slots.phase_for(motor) + slots.interval_s + 1e-9
            tasks[slots][axis].begin(None)
            motor._target_receipt.result(timeout=1)
            assert tasks[arm][axis].begin(None) is None
            assert motor._type2_sample == old_samples[axis]
            if axis + 1 < len(motors):
                # Another joint's position has not been sent in this slot.
                assert tasks[arm][axis + 1].begin(None) is not None
        worker.join(1)
        assert not errors
        for axis, motor in enumerate(motors):
            clock.now = slots.phase_for(motor) + 2 * slots.interval_s + 1e-9
            assert tasks[arm][axis].begin(None) is not None
            assert motor._type2_sample == old_samples[axis]
    finally:
        if worker is not None:
            worker.join(1)
        arm.stop_polling()
        dispatcher._tx.close()


@pytest.mark.parametrize(
    "options",
    [
        {"respond": False},
        {"reply_type": 24},
        {"destination": 0x00},
        {"first_only": True},
    ],
)
def test_missing_type2_ack_fails_without_enabling_reports(options):
    d = ReportingDispatcher(**options)
    arm = make_arm(A7lite, d)
    arm._closed = False
    try:
        with pytest.raises(StateError, match="acknowledge"):
            arm.start_polling(PollingPlan(joint_state_hz=300))
        assert all(bytes(m.data)[6] == 0 for m in d.sent)
        assert not getattr(arm, "_polling", False)
        assert getattr(d, "_arm_periodic_scheduler", None) is None
    finally:
        d._tx.close()
