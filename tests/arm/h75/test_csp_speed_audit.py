"""Audit real H75 command timing with a virtual clock and no physical CAN."""

import threading

import numpy as np
import pytest

from linkerbot_arm import CANError, ControlMode, Pose, StateError
from linkerbot_arm.arm.common import _stream
from tests.arm.h75.test_h75 import arm as arm
from tests.arm.h75.test_h75 import frames
from tests.test_motion_batches import QueuedDispatcher

PROFILE = dict(max_velocity=0.12, acceleration=0.3, deceleration=0.07)
TARGET = [0.02, -0.012, 0, 0.005, -0.008, 0.016, 0]
POSE = Pose(x=0.01, y=0, z=0, rx=0, ry=0, rz=0)


@pytest.fixture
def rig(arm, monkeypatch):
    arm.set_control_mode(ControlMode.CSP)
    arm.enable()
    arm._can_dispatcher.sent.clear()
    clock = [0.0]
    samples = []
    wait = arm._motion_timer._wait_cancelled
    send = arm._set_angles
    monkeypatch.setattr(_stream.time, "perf_counter", lambda: clock[0])

    def advance(seconds):
        clock[0] += seconds
        return wait(0)

    def record(q, **kwargs):
        send(q, **kwargs)
        samples.append((clock[0], list(q)))

    monkeypatch.setattr(arm._motion_timer, "_wait_cancelled", advance)
    monkeypatch.setattr(arm, "_set_angles", record)
    return arm, clock, samples, advance


def assert_profile(samples, start, start_time, end_time, profile=PROFILE):
    """Check finite differences of observed commands, including both rests."""
    positions = np.asarray([start, *[q for _, q in samples], samples[-1][1]])
    times = np.asarray([start_time, *[t for t, _ in samples], end_time])
    dt = np.diff(times)
    assert np.min(dt) >= 0.01 - 1e-10
    velocity = np.diff(positions, axis=0) / dt[:, None]
    previous = np.vstack([np.zeros(7), velocity[:-1]])
    changes = np.abs(velocity - previous) / dt[:, None]
    reversing = previous * velocity < 0
    accelerating = (np.abs(velocity) > np.abs(previous)) | reversing
    braking = (np.abs(velocity) <= np.abs(previous)) | reversing
    assert np.max(np.abs(velocity)) <= profile["max_velocity"] + 1e-8
    assert np.max(changes[accelerating], initial=0) <= profile["acceleration"] + 1e-7
    assert np.max(changes[braking], initial=0) <= profile["deceleration"] + 1e-7


@pytest.mark.parametrize("method", ["move_j", "move_p"])
@pytest.mark.parametrize("pause_after", [1, 20, 55])
@pytest.mark.parametrize("pause", [0.035, 0.2])
def test_scheduler_stall_preserves_speed_and_independent_ramps(
    rig, monkeypatch, method, pause_after, pause
):
    robot, clock, samples, advance = rig
    robot.inverse_kinematics = lambda *a, **k: TARGET[:]
    paused = False

    def delayed(seconds):
        nonlocal paused
        if seconds and len(samples) == pause_after and not paused:
            clock[0] += pause
            paused = True
        return advance(seconds)

    monkeypatch.setattr(robot._motion_timer, "_wait_cancelled", delayed)
    getattr(robot, method)(TARGET if method == "move_j" else POSE, **PROFILE)
    assert paused
    assert_profile(samples, [0] * 7, 0, clock[0])
    np.testing.assert_array_equal(samples[-1][1], TARGET)
    # Runtime timing stretches every joint together; never changes the path.
    moving = np.flatnonzero(TARGET)
    progress = (
        np.asarray([q for _, q in samples])[:, moving] / np.asarray(TARGET)[moving]
    )
    np.testing.assert_allclose(
        progress, np.repeat(progress[:, :1], len(moving), axis=1), atol=1e-12
    )


@pytest.mark.parametrize("method", ["move_j", "move_p"])
def test_repeated_and_reverse_moves_do_not_jump_to_lagging_feedback(rig, method):
    robot, clock, samples, _ = rig
    target = TARGET[:]
    robot.inverse_kinematics = lambda *a, **k: target[:]

    def argument():
        return target if method == "move_j" else POSE

    getattr(robot, method)(argument(), **PROFILE)
    assert robot.get_angles() == [0] * 7  # Feedback deliberately never catches up.
    assert robot.get_control_angles() == TARGET
    samples.clear()
    getattr(robot, method)(argument(), **PROFILE)
    assert samples == []
    target = [-value / 2 for value in TARGET]
    began = clock[0]
    getattr(robot, method)(argument(), **PROFILE)
    assert_profile(samples, TARGET, began, clock[0])
    np.testing.assert_array_equal(samples[-1][1], target)


@pytest.mark.parametrize("method", ["move_j", "move_p"])
def test_real_target_fifo_cannot_build_a_motion_backlog(rig, monkeypatch, method):
    robot, clock, samples, advance = rig
    dispatcher = QueuedDispatcher(capacity=7, clock=lambda: clock[0])
    robot._can_dispatcher = dispatcher
    for motor in robot._motors:
        motor._dispatcher = dispatcher
    robot.inverse_kinematics = lambda *a, **k: TARGET[:]
    maximum = 0
    release = 0.2
    dispatched = []

    # Observe transport completion through its real batch receipts; drain the
    # caller-owned arbiter only when the simulated backend is available.
    def deliver(seconds):
        nonlocal maximum
        result = advance(seconds)
        maximum = max(maximum, dispatcher._tx.get_health().pending_fifo)
        if clock[0] >= release:
            before = len(dispatcher.sent)
            dispatcher._tx.drain()
            dispatched.extend(
                (clock[0], m.arbitration_id) for m in dispatcher.sent[before:]
            )
        return result

    monkeypatch.setattr(robot._motion_timer, "_wait_cancelled", deliver)
    try:
        getattr(robot, method)(TARGET if method == "move_j" else POSE, **PROFILE)
        assert maximum == 7
        assert dispatcher._last_target_receipt.done()
        assert len(dispatcher.sent) == len(samples) * 7
        first_joint = [t for t, mid in dispatched if mid == 61]
        assert np.min(np.diff(first_joint)) >= 0.01 - 1e-9
        assert_profile(samples, [0] * 7, 0, clock[0])
    finally:
        dispatcher._tx.close()


@pytest.mark.parametrize("cancel", [True, False])
def test_pending_delivery_wait_is_cancellable_and_reports_errors(
    rig, monkeypatch, cancel
):
    robot, clock, samples, advance = rig
    dispatcher = QueuedDispatcher(capacity=7, clock=lambda: clock[0])
    robot._can_dispatcher = dispatcher
    for motor in robot._motors:
        motor._dispatcher = dispatcher

    def interrupted(seconds):
        if dispatcher._last_target_receipt is not None:
            if cancel:
                robot._motion_timer.cancel()
            else:
                dispatcher._last_target_receipt._fail(
                    RuntimeError("injected CAN delivery failure")
                )
        return advance(seconds)

    monkeypatch.setattr(robot._motion_timer, "_wait_cancelled", interrupted)
    try:
        if cancel:
            robot.move_j(TARGET, **PROFILE)
        else:
            with pytest.raises(CANError, match="injected CAN delivery failure"):
                robot.move_j(TARGET, **PROFILE)
        assert len(samples) == 1
        assert not robot.is_moving()
        assert not dispatcher.sent
    finally:
        dispatcher._tx.close()


def test_external_position_writer_cannot_override_owned_csp_stream(arm, monkeypatch):
    arm.set_control_mode(ControlMode.CSP)
    arm.enable()
    entered, release = threading.Event(), threading.Event()
    wait = arm._motion_timer._wait_cancelled

    def paused(seconds):
        if seconds and not entered.is_set():
            entered.set()
            assert release.wait(2)
        return wait(seconds)

    monkeypatch.setattr(arm._motion_timer, "_wait_cancelled", paused)
    arm.move_j(TARGET, blocking=False, **PROFILE)
    try:
        assert entered.wait(1)
        with pytest.raises(StateError, match="external targets"):
            arm._set_angles([1.0] * 7)
        arm.emergency_stop()  # Explicit stopping still has admission.
        stopped = frames(arm)
    finally:
        release.set()
    arm.wait_motion_done()
    assert frames(arm) == stopped


@pytest.mark.parametrize(
    "target, profile",
    [([1e-320] * 7, PROFILE), (TARGET, {**PROFILE, "acceleration": 1e-320})],
)
def test_unrepresentable_normalized_profile_rejected_before_any_target(
    rig, target, profile
):
    robot, _, samples, _ = rig
    with pytest.raises(StateError, match="CSP joint profile"):
        robot.move_j(target, **profile)
    assert not samples


@pytest.mark.parametrize("method", ["move_j", "move_p"])
def test_async_motion_captures_limits_before_caller_can_mutate_them(
    rig, monkeypatch, method
):
    robot, clock, samples, _ = rig
    entered, release = threading.Event(), threading.Event()
    original = robot._execute_csp_point
    robot.inverse_kinematics = lambda *a, **k: [0.2] * 7
    limits = {name: [value] * 7 for name, value in PROFILE.items()}

    def paused(target, **captured):
        entered.set()
        assert release.wait(2)
        original(target, **captured)

    monkeypatch.setattr(robot, "_execute_csp_point", paused)
    getattr(robot, method)(
        [0.2] * 7 if method == "move_j" else POSE, blocking=False, **limits
    )
    try:
        assert entered.wait(1)
        for values in limits.values():
            values[:] = [1.0] * 7
    finally:
        release.set()
    robot.wait_motion_done()
    assert_profile(samples, [0] * 7, 0, clock[0])


def test_async_movep_captures_pose_before_delayed_ik_reads_it(rig):
    robot, _, _, _ = rig
    entered, release = threading.Event(), threading.Event()
    observed = []
    target = POSE.model_copy()

    def solve(pose, **kwargs):
        entered.set()
        assert release.wait(2)
        observed.append(pose.x)
        return TARGET[:]

    robot.inverse_kinematics = solve
    robot.move_p(target, blocking=False, **PROFILE)
    try:
        assert entered.wait(1)
        target.x = 0.5
    finally:
        release.set()
    robot.wait_motion_done()
    assert observed == [POSE.x]


def test_asymmetric_interval_handles_mixed_signs_reversal_and_stopped_axes():
    from linkerbot_arm.arm.common._motion import _point_target_interval

    random = np.random.default_rng(75)
    for _ in range(200):
        target = random.uniform(-0.001, 0.001, 7)
        target[2] = 0
        previous_velocity = random.uniform(-0.12, 0.12, 7)
        acceleration = random.uniform(0.1, 0.3, 7)
        braking = random.uniform(0.01, 0.07, 7)
        elapsed = random.choice([0.01, 0.035, 0.2])
        interval = _point_target_interval(
            [0] * 7,
            target,
            previous_velocity,
            [0.12] * 7,
            acceleration,
            elapsed,
            decelerations=braking,
        )
        velocity = target / interval
        change = np.abs(velocity - previous_velocity) / interval
        reversing = velocity * previous_velocity < 0
        bound = np.where(
            np.abs(velocity) > np.abs(previous_velocity), acceleration, braking
        )
        bound[reversing] = np.minimum(acceleration[reversing], braking[reversing])
        assert interval >= elapsed
        assert np.max(np.abs(velocity)) <= 0.12 + 1e-8
        assert np.all(change <= bound + 1e-8)
