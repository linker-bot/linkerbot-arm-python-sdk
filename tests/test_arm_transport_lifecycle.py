"""Explicit dispatcher compatibility with real virtual CAN and fake motors."""

import importlib
import sys
import threading
import time
import types
import uuid

import pytest
from linkerbot_transport.can.can import CANMessageDispatcher as TransportDispatcher

from linkerbot_arm import A7, H75, P7, A7lite, PollingPlan
from linkerbot_arm.comm.can import CANMessageDispatcher
from linkerbot_arm.exceptions import CANError


@pytest.fixture(params=[A7, A7lite, P7, H75])
def constructed_arm(request, monkeypatch):
    monkeypatch.setenv("LINKERBOT_ARM_TRANSPORT", "dispatcher")
    cls = request.param
    module = importlib.import_module(cls.__module__)
    events = []
    dispatchers = []
    fake_lite_motors = {}

    def open_dispatcher(name, backend, **kwargs):
        events.append(("open", name, backend))
        dispatcher = CANMessageDispatcher(name, backend, **kwargs)
        dispatchers.append(dispatcher)
        stop = dispatcher.stop

        def tracked_stop():
            events.append(("close_bus",))
            stop()

        monkeypatch.setattr(dispatcher, "stop", tracked_stop)
        return dispatcher

    def motor_type(kind):
        class FakeMotor:
            def __init__(self, id, dispatcher, **kwargs):
                self._id = id
                self._dispatcher = dispatcher
                self.kind = kind
                self._type2_sample = (0, None)
                self._feedback = types.SimpleNamespace(angle_received_at=None)
                if kind == "A7liteMotor":
                    fake_lite_motors[id] = self
                events.append(("motor", id, kind))

            def check_alive(self, timeout_s=0.02):
                events.append(("check", self._id))
                return True

            def read_initial_state(self):
                events.append(("initial", self._id))

            def ensure_ptm_mode(self, timeout_s=0.2, *, allow_write=False):
                events.append(("ptm", self._id))

            def has_initial_data(self):
                events.append(("has_initial", self._id))
                return True

            def _probe_state_query(self):
                events.append(("probe_fa", self._id))

            def start_polling(self, intervals, *, combined_interval_s=None):
                if combined_interval_s is not None:
                    events.append(("combined_interval", self._id, combined_interval_s))
                events.append(("poll", self._id, intervals))

            def _start_polling(self, intervals, combined_interval_s):
                self.start_polling(intervals, combined_interval_s=combined_interval_s)

            def _start_planned_polling(self, interval_s):
                events.append(("wrist_poll", self._id, interval_s))

            def stop_polling(self):
                events.append(("stop_poll", self._id))

            def start_reporting(self):
                events.append(("report", self._id))

        return FakeMotor

    def from_builtin(model, side, **kwargs):
        events.append(("kinematics", model, side, kwargs))
        return object()

    # Avoid importing Pinocchio in the minimum-dependency environment.
    kinetix = types.ModuleType("linkerbot_arm.arm.kinetix")
    kinetix.ArmKinetix = types.SimpleNamespace(from_builtin=from_builtin)
    monkeypatch.setitem(sys.modules, kinetix.__name__, kinetix)
    monkeypatch.setattr(module, "CANMessageDispatcher", open_dispatcher)
    for name in ("A7Motor", "A7liteMotor", "MotorV2", "H75Motor"):
        if hasattr(module, name):
            monkeypatch.setattr(module, name, motor_type(name))

    if cls is A7lite:

        def confirm_report_off(dispatcher, message):
            mid = message.arbitration_id & 255
            motor = fake_lite_motors[mid]
            motor._type2_sample = (motor._type2_sample[0] + 1, time.monotonic())
            events.append(("report_off", mid))

        monkeypatch.setattr(module, "send_checked", confirm_report_off)

    def construct(side, **options):
        arm = cls(side, "arm-lifecycle-" + uuid.uuid4().hex, "virtual", **options)
        monkeypatch.setattr(
            arm._motion_timer, "wait_done", lambda: events.append(("wait_motion",))
        )
        return arm

    yield cls, construct, events
    for dispatcher in dispatchers:
        dispatcher.stop()


@pytest.mark.parametrize("side,first_id", [("left", 61), ("right", 51)])
def test_constructor_and_normal_close_order(constructed_arm, side, first_id):
    cls, construct, events = constructed_arm
    arm = construct(side)
    ids = list(range(first_id, first_id + 7))
    assert [m._id for m in arm._motors] == ids
    assert all(m._dispatcher is arm._can_dispatcher for m in arm._motors)
    assert isinstance(arm._can_dispatcher, TransportDispatcher)
    assert arm.can_interface is arm._can_dispatcher.can_interface
    assert arm._closed is False
    if cls is A7lite:
        assert arm.control_modes is None
    else:
        assert arm._control_mode is None
    kinds = (
        ["H75Motor"] * 7
        if cls is H75
        else (["A7liteMotor"] * 7 if cls is A7lite else ["A7Motor"] * 7)
    )
    if cls is P7:
        kinds[5:] = ["MotorV2"] * 2
    assert events[0] == ("open", arm.can_interface.interface_name, "virtual")
    assert events[1:8] == [("motor", id, kind) for id, kind in zip(ids, kinds)]
    model = {A7: "a7", A7lite: "a7_lite", P7: "p7", H75: "h75"}[cls]
    assert events[8] == (
        "kinematics",
        model,
        side,
        {"tcp_offset": [0.0] * 3, "world_frame": "urdf"},
    )
    expected = [("check", id) for id in ids]
    if cls is P7:
        expected += [("ptm", id) for id in ids[5:]]
    expected += [("initial", id) for id in ids]
    if cls is not A7lite:
        expected += [("has_initial", id) for id in ids]
    if cls is P7:
        expected += [("probe_fa", id) for id in ids[5:]]
    assert events[9:] == expected
    assert not arm._polling

    events.clear()
    arm.start_polling(PollingPlan(joint_state_hz=400, temperature_hz=1))
    assert arm._polling
    if cls is A7lite:
        assert events == [("report_off", id) for id in ids] * 2
    else:
        expected = []
        for mid in ids:
            if cls is P7 and mid in ids[5:]:
                expected.append(("wrist_poll", mid, 1 / 400))
            else:
                expected += [
                    ("combined_interval", mid, 1 / 400),
                    ("poll", mid, {0x5F: 1.0}),
                ]
        assert events == expected

    events.clear()
    assert arm.close() is None
    expected_close = [] if cls is A7lite else [("stop_poll", id) for id in ids]
    assert events == [("wait_motion",)] + expected_close + [("close_bus",)]
    assert arm._closed is True
    assert not arm._can_dispatcher._recv_thread.is_alive()
    assert not arm._can_dispatcher._send_thread.is_alive()
    events.clear()
    arm.close()
    assert events == []


def test_context_manager_closes_and_propagates_body_exception(constructed_arm):
    _, construct, events = constructed_arm
    arm = construct("left")
    with pytest.raises(ValueError, match="body failure"):
        with arm as entered:
            assert entered is arm
            raise ValueError("body failure")
    assert arm._closed
    assert events[-1] == ("close_bus",)


def test_backend_fault_still_marks_arm_closed(constructed_arm, monkeypatch):
    _, construct, _ = constructed_arm
    arm = construct("left")
    error = OSError("simulated bus disconnect")
    dispatcher = arm._can_dispatcher
    dispatcher._max_consecutive_errors = 1
    fault_reported = threading.Event()
    callback = dispatcher._on_bus_error
    errors = []

    def on_error(value):
        errors.append(value)
        callback(value)
        fault_reported.set()

    def fail_recv(timeout):
        raise error

    monkeypatch.setattr(dispatcher, "_on_bus_error", on_error)
    monkeypatch.setattr(dispatcher._bus, "recv", fail_recv)
    assert fault_reported.wait(1)
    assert arm._closed is True
    assert arm._bus_error is error
    dispatcher._handle_bus_error(OSError("another error"))
    assert errors == [error]
    with pytest.raises(CANError, match="simulated bus disconnect"):
        dispatcher.send(None)
    arm.close()
    assert arm._resources_closed
    assert dispatcher._bus._is_shutdown
    assert not dispatcher._recv_thread.is_alive()
