"""Exercise planned telemetry using the production motor frame encoders."""

import pytest

from linkerbot_arm import A7, H75, P7, A7lite, PollingPlan, ValidationError
from linkerbot_arm.arm.a7.motor import A7Motor
from linkerbot_arm.arm.h75.motor import H75Motor
from linkerbot_arm.arm.p7.motor_v2 import MotorV2
from tests.test_lite_polling import ReportingDispatcher
from tests.test_motion_batches import QueuedDispatcher, make_arm


class ManualScheduler:
    def __init__(self):
        self.tasks = {}

    def replace(self, owner, tasks):
        self.tasks[owner] = tasks

    def remove(self, owner):
        self.tasks.pop(owner, None)

    def wake(self, _receipt=None):
        pass


@pytest.fixture
def arm_factory(monkeypatch):
    resources = []
    monkeypatch.setattr(A7Motor, "_probe_current_feedback", lambda self: None)
    monkeypatch.setattr(H75Motor, "_read_register", lambda *args: bytes(7))

    def create(cls):
        bus = ReportingDispatcher() if cls is A7lite else QueuedDispatcher(capacity=64)
        bus._arm_periodic_scheduler = scheduler = ManualScheduler()
        if cls is H75:
            arm = H75.__new__(H75)
            arm._can_dispatcher = bus
            arm._motors = [H75Motor(mid, bus) for mid in range(51, 58)]
        else:
            arm = make_arm(cls, bus)
        arm._polling = arm._closed = False
        for motor in arm._motors:
            if isinstance(motor, MotorV2):
                motor._heartbeat_ready = True
        resources.append((arm, bus))
        return arm, bus, scheduler

    yield create
    for arm, bus in resources:
        arm.stop_polling()
        bus._tx.close()


def commands(bus, tasks):
    before = len(bus.sent)
    for task in tasks:
        pending = task.begin(lambda: None)
        bus._tx.drain()
        if pending is not None:
            if hasattr(pending, "send_receipt"):
                pending.cancel()
            else:
                pending.result(timeout=1)
    return [bytes(msg.data) for msg in bus.sent[before:]]


@pytest.mark.parametrize("cls", [A7, P7])
def test_v1_plan_reads_packed_state_and_temperature_without_split_state_queries(
    arm_factory, cls
):
    arm, bus, scheduler = arm_factory(cls)
    arm.start_polling(PollingPlan(joint_state_hz=400, temperature_hz=1))
    tasks = scheduler.tasks[arm._motors[0]]
    assert [t.interval_s for t in tasks] == [0.0025, 1.0]
    assert commands(bus, tasks) == [b"\x08\x00\x00\x00\x00", b"\x5f"]

    if cls is P7:
        wrist = scheduler.tasks[arm._motors[-1]]
        assert [t.interval_s for t in wrist] == [0.0025]
        assert commands(bus, wrist) == [bytes([0xFF] * 7 + [0xFA])]


def test_p7_temperature_only_uses_fa_and_keeps_watchdog(arm_factory):
    arm, bus, scheduler = arm_factory(P7)
    arm.start_polling(PollingPlan(temperature_hz=1))
    assert bus._feedback_slots is None
    assert commands(bus, scheduler.tasks[arm._motors[0]]) == [b"\x5f"]
    wrist = scheduler.tasks[arm._motors[-1]]
    assert [t.interval_s for t in wrist] == [1.0, 0.2]
    assert commands(bus, wrist) == [bytes([0xFF] * 7 + [0xFA])]


@pytest.mark.parametrize(
    "plan, rates, opcodes",
    [
        (PollingPlan(400, 50, 1), [0.0025, 1.0], [0x94, 0x5F]),
        (PollingPlan(300, 500), [1 / 300, 0.002], [0x94, 0x04]),
        (PollingPlan(current_hz=50), [0.02], [0x04]),
    ],
)
def test_h75_reuses_current_only_when_joint_stream_covers_it(
    arm_factory, plan, rates, opcodes
):
    arm, bus, scheduler = arm_factory(H75)
    arm.start_polling(plan)
    tasks = scheduler.tasks[arm._motors[0]]
    assert [t.interval_s for t in tasks] == rates
    assert commands(bus, tasks) == [bytes([opcode]) for opcode in opcodes]


def test_lite_uses_same_type2_stream_for_temperature(arm_factory):
    arm, bus, scheduler = arm_factory(A7lite)
    arm.start_polling(PollingPlan(joint_state_hz=400, temperature_hz=1))
    assert [t.interval_s for t in scheduler.tasks[arm]] == [0.0025] * 7
    assert arm.get_temperatures() == [30.0] * 7

    arm.start_polling(PollingPlan(temperature_hz=1))
    assert bus._feedback_slots is None  # no 1-second slot for position writes
    assert [t.interval_s for t in scheduler.tasks[arm]] == [1.0]
    arm.start_polling(PollingPlan())
    assert not scheduler.tasks


@pytest.mark.parametrize("cls", [A7, P7, A7lite])
def test_unsupported_current_keeps_running_plan(arm_factory, cls):
    arm, _, scheduler = arm_factory(cls)
    arm.start_polling(PollingPlan(joint_state_hz=400))
    active = dict(scheduler.tasks)
    with pytest.raises(ValidationError, match="measured current"):
        arm.start_polling(PollingPlan(joint_state_hz=400, current_hz=50))
    assert scheduler.tasks == active


@pytest.mark.parametrize("bad", [True, -1, float("nan"), float("inf"), 5e-324, "400"])
def test_polling_plan_rejects_invalid_rates(bad):
    with pytest.raises(ValidationError, match="joint_state_hz"):
        PollingPlan(joint_state_hz=bad)


@pytest.mark.parametrize("cls", [A7, P7, H75, A7lite])
def test_only_explicit_plans_are_accepted_without_replacing_active_work(
    arm_factory, cls
):
    arm, bus, scheduler = arm_factory(cls)
    arm.start_polling(PollingPlan(joint_state_hz=300))
    active = dict(scheduler.tasks)
    slots = bus._feedback_slots
    for args, kwargs in [
        ((), {}),
        ((400,), {}),
        (({0x06: 0.01},), {}),
        ((), {"intervals": {0x06: 0.01}}),
    ]:
        with pytest.raises(TypeError):
            arm.start_polling(*args, **kwargs)
    assert scheduler.tasks == active
    assert bus._feedback_slots is slots

    arm.start_polling(PollingPlan())
    assert bus._feedback_slots is None
    if cls is P7:
        assert set(scheduler.tasks) == set(arm._motors[5:])
        # Idle watchdog stays available, but all-zero must not poll for FA.
        assert commands(bus, scheduler.tasks[arm._motors[-1]]) == []
    else:
        assert not scheduler.tasks


@pytest.mark.parametrize("cls", [A7, P7, H75])
@pytest.mark.parametrize("error_type", [ValueError, KeyboardInterrupt])
def test_partial_setup_rolls_back_slots_and_motor_tasks(
    arm_factory, monkeypatch, cls, error_type
):
    arm, bus, scheduler = arm_factory(cls)
    motor = arm._motors[3]
    method = "start_polling" if cls is H75 else "_start_polling"
    start = getattr(motor, method)

    def fail(*args, **kwargs):
        start(*args, **kwargs)
        raise error_type("polling setup failed")

    with monkeypatch.context() as patch:
        patch.setattr(motor, method, fail)
        with pytest.raises(error_type, match="polling setup failed"):
            arm.start_polling(PollingPlan(joint_state_hz=400))
    assert not scheduler.tasks
    assert bus._feedback_slots is None
    assert not arm._polling
    arm.start_polling(PollingPlan(joint_state_hz=400))
    assert arm._polling
