"""Stop cancellation and healthy resume using actual SDK motor encoders."""

import threading
import time

import can
import pytest
from linkerbot_transport import SendReceipt, TransmitArbiter

from linkerbot_arm import A7, P7, A7lite, JointFeedback, StateError
from linkerbot_arm._transport.targets import TargetQueueMixin
from tests.test_motion_batches import make_arm


class Dispatcher(TargetQueueMixin):
    def __init__(self):
        self._init_target_queue()
        self.sent = []
        self.entered = threading.Event()
        self.release = threading.Event()
        self._tx = TransmitArbiter(
            lambda work: self._dispatch_arm_work(work, self.dispatch)
        )
        self._tx.open(generation=1)

    def subscribe(self, callback):
        pass

    def send(self, message):
        self._tx.submit_fifo(message, endpoint_id="arm")

    def _submit_target_frames(self, frames, **options):
        return self._tx.submit_fifo_batch(frames, endpoint_id="arm", **options)

    def dispatch(self, message):
        if bytes(message.data) == b"block":
            self.entered.set()
            assert self.release.wait(2)
        self.sent.append(message)
        return SendReceipt.completed()


@pytest.fixture
def arm_factory():
    resources = []

    def create(cls):
        d = Dispatcher()
        resources.append(d)
        arm = make_arm(cls, d)
        arm._closed = False
        stamp = time.monotonic()
        for m in arm._motors:
            m._feedback = JointFeedback(0.0, 0.0, 0.0, stamp, stamp, stamp)
            m._enabled = True
            m._fault_code = 0
        return arm, d

    yield create
    for d in resources:
        d.release.set()
        scheduler = getattr(d, "_arm_periodic_scheduler", None)
        if scheduler is not None:
            scheduler.close()
        d._tx.close()


@pytest.mark.parametrize("cls", [A7, A7lite, P7])
def test_stop_discards_targets_retains_queries_and_resume_never_replays(
    arm_factory, cls
):
    arm, d = arm_factory(cls)
    d.send(can.Message(arbitration_id=1, data=b"block"))
    assert d.entered.wait(1)
    arm.set_angles([0.5] * 7)
    cancelled = d._last_target_receipt
    d.send(can.Message(arbitration_id=1, data=b"read"))
    errors = []

    def stop():
        try:
            arm.emergency_stop()
        except Exception as e:
            errors.append(e)

    worker = threading.Thread(target=stop)
    worker.start()
    deadline = time.monotonic() + 1
    while not cancelled.done() and time.monotonic() < deadline:
        time.sleep(0.001)
    assert cancelled.done() and cancelled.exception()
    d.release.set()
    worker.join(2)
    assert not worker.is_alive() and not errors
    assert [bytes(m.data) for m in d.sent[:2]] == [b"block", b"read"]
    with pytest.raises(StateError):
        arm.set_angles([0.7] * 7)
    stop_frames = list(d.sent)
    arm.resume()
    assert d.sent == stop_frames
    assert not getattr(arm._motion_timer, "_halted", False)
    assert all(m.control_angle.angle == 0 for m in arm._motors)
    arm.set_angles([0.15] * 7)
    d._last_target_receipt.result(timeout=1)
    assert all(m.control_angle.angle == pytest.approx(0.15) for m in arm._motors)
    assert not hasattr(arm, "get_feedback")


@pytest.mark.parametrize("cls", [A7, A7lite, P7])
@pytest.mark.parametrize("failure", ["stale", "disabled", "fault", "worker"])
def test_resume_rejects_unready_state_without_movement(arm_factory, cls, failure):
    arm, d = arm_factory(cls)
    arm.emergency_stop()
    d.sent.clear()
    if failure == "stale":
        arm._motors[-1]._feedback = JointFeedback()
    elif failure == "disabled":
        arm._motors[-1]._enabled = False
    elif failure == "fault":
        arm._motors[-1]._fault_code = 1
    else:
        arm._motion_timer._stream_active = True
    try:
        with pytest.raises(StateError):
            arm.resume()
        assert not d.sent and arm._motion_timer._halted
    finally:
        arm._motion_timer._stream_active = False


def test_failed_hold_does_not_disable_or_allow_old_heartbeat(arm_factory):
    arm, d = arm_factory(P7)
    for motor in arm._motors:
        motor._feedback = JointFeedback()
    with pytest.raises(StateError, match="stale"):
        arm.emergency_stop()
    assert arm._motion_timer._halted and not d._hold_ready
    assert not d.sent

    stamp = time.monotonic()
    for motor in arm._motors:
        motor._feedback = JointFeedback(0.0, 0.0, 0.0, stamp, stamp, stamp)
    with pytest.raises(StateError, match="hold was not dispatched"):
        arm.resume()
    assert not d.sent
    arm.emergency_stop()
    before_resume = list(d.sent)
    arm.resume()
    assert d.sent == before_resume


def test_p7_idle_heartbeat_keeps_stop_hold(arm_factory):
    arm, d = arm_factory(P7)
    motor = arm._motors[-1]
    motor.set_angle(0.8)
    motor._target_receipt.result(timeout=1)
    arm.emergency_stop()
    d.sent.clear()
    motor._target_receipt = None
    motor._control_angle.timestamp = 0
    motor._feedback_interval = 0.003
    motor._heartbeat_once(None)
    if motor._heartbeat_receipt:
        motor._heartbeat_receipt.result(timeout=1)
    assert motor.control_angle.angle == 0 and d.sent
    assert bytes(d.sent[-1].data) == motor._build_ptm_frame(0.0, 0.0)


@pytest.mark.parametrize("interval", [1 / 300, 0.2])
def test_p7_failed_hold_keeps_state_queries_running(arm_factory, interval):
    arm, dispatcher = arm_factory(P7)
    motor = arm._motors[-1]
    for joint in arm._motors:
        joint._feedback = JointFeedback()
    with pytest.raises(StateError, match="stale"):
        arm.emergency_stop()
    motor._feedback_interval = interval
    motor._heartbeat_once(None)
    motor._feedback_query_receipt.result(timeout=1)
    assert dispatcher.sent
    assert bytes(dispatcher.sent[-1].data) == b"\xff" * 7 + b"\xfa"
    assert not dispatcher._hold_ready and arm._motion_timer._halted
