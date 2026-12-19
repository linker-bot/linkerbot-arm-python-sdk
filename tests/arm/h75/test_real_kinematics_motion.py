"""Exercise H75 planners against both installed URDFs, without physical CAN."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from linkerbot_arm import ControlMode
from linkerbot_arm.arm.common.model import AngleState
from tests.arm.h75.test_h75 import arm as arm


@pytest.fixture(params=["left", "right"])
def model_arm(arm, request):
    pytest.importorskip("pinocchio")
    from linkerbot_arm.arm.kinetix import ArmKinetix

    arm._kx = ArmKinetix.from_builtin("h75", request.param)
    start = [(a + b) / 2 for a, b in arm.get_joint_limits()]
    for motor, value in zip(arm._motors, start):
        motor._angle = AngleState(angle=value, timestamp=1)
        motor._control_angle = motor._angle
    arm.set_control_mode(ControlMode.CSP)
    arm.enable()
    return arm, start


def rotation(pose):
    return Rotation.from_euler("zyx", [pose.rz, pose.ry, pose.rx])


@pytest.mark.parametrize("axis", ["x", "y", "z", "rx", "ry", "rz"])
@pytest.mark.parametrize("direction", [-1, 1])
def test_real_movel_follows_cartesian_line_and_preserves_joint_bounds(
    model_arm, monkeypatch, axis, direction
):
    robot, start = model_arm
    pose = robot.forward_kinematics(start)
    delta = direction * (0.004 if len(axis) == 1 else 0.015)
    target = pose.model_copy(update={axis: getattr(pose, axis) + delta})
    points = []
    monkeypatch.setattr(
        "linkerbot_arm.arm.h75.h75.stream_positions", lambda a, p, **k: points.extend(p)
    )
    robot.move_l(
        target,
        current_angles=start,
        current_pose=pose,
        max_velocity=0.01,
        acceleration=0.05,
        joint_max_velocity=0.2,
        joint_acceleration=0.5,
        joint_deceleration=0.35,
    )
    assert len(points) > 1
    info = robot.get_last_move_l_plan()
    assert max(info["peak_joint_velocity"]) <= 0.2 + 1e-8
    assert max(info["peak_joint_acceleration"]) <= 0.5 + 1e-8
    assert max(info["peak_joint_deceleration"]) <= 0.35 + 1e-8
    actual = [robot.forward_kinematics(q) for q in points]
    np.testing.assert_allclose(
        actual[-1].to_list()[:3], target.to_list()[:3], atol=1e-8
    )
    assert (rotation(actual[-1]).inv() * rotation(target)).magnitude() < 1e-8
    if len(axis) == 1:
        stationary = [name for name in ("x", "y", "z") if name != axis]
        for p in actual:
            for name in stationary:
                assert abs(getattr(p, name) - getattr(pose, name)) < 1e-8
            assert (rotation(p).inv() * rotation(pose)).magnitude() < 1e-8
        progress = [(getattr(p, axis) - getattr(pose, axis)) / delta for p in actual]
        assert np.min(np.diff(progress)) >= -1e-7
        assert min(progress) >= -1e-7 and max(progress) <= 1 + 1e-7
    else:
        for p in actual:
            np.testing.assert_allclose(p.to_list()[:3], pose.to_list()[:3], atol=1e-8)


def test_real_movep_solves_endpoint_and_plans_synchronized_joints(
    model_arm, monkeypatch
):
    robot, start = model_arm
    target_angles = np.asarray(start) + [
        0.01,
        0.005,
        -0.005,
        0.01,
        0.005,
        -0.005,
        0.005,
    ]
    target = robot.forward_kinematics(target_angles.tolist())
    points = []
    monkeypatch.setattr(
        "linkerbot_arm.arm.h75.h75.stream_positions", lambda a, p, **k: points.extend(p)
    )
    robot.move_p(
        target,
        current_angles=start,
        max_velocity=0.2,
        acceleration=0.5,
        deceleration=0.35,
    )
    actual = robot.forward_kinematics(points[-1])
    np.testing.assert_allclose(actual.to_list()[:3], target.to_list()[:3], atol=1e-4)
    assert (rotation(actual).inv() * rotation(target)).magnitude() < 1e-4
    displacement = np.asarray(points[-1]) - start
    moving = np.abs(displacement) > 1e-10
    progress = (
        np.asarray(points)[:, moving] - np.asarray(start)[moving]
    ) / displacement[moving]
    np.testing.assert_allclose(
        progress, np.repeat(progress[:, :1], sum(moving), axis=1), atol=1e-8
    )
