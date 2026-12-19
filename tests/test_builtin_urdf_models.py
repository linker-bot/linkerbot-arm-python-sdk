"""Check serial models and compare H75 against the independent dual-arm CAD.

No arm constructor or CAN device is used. The CAD fixture is the supplied
H75_URDF_XC1.urdf, with line endings and comment trailing whitespace normalized.
"""

import hashlib
import xml.etree.ElementTree as ET
from importlib.resources import files
from math import radians
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

REFERENCE = Path(__file__).parent / "fixtures/h75_xc_reference.urdf"
REFERENCE_SHA256 = "9ca0c689b419239c26b8093c527a0a982711f26bc8824255ffb39cc500c368c8"
SIGNS = {
    "left": np.array([-1, 1, -1, 1, -1, 1, -1]),
    "right": np.array([1, -1, -1, 1, -1, 1, -1]),
}


def builtin_path(model, side):
    return files("linkerbot_arm.arm.kinetix.urdf") / f"{model}__{side}.urdf"


def vector(node, attribute, default="0 0 0"):
    return np.fromstring(node.get(attribute, default), sep=" ")


def serial_chain(tree):
    links = {link.get("name") for link in tree.findall("link")}
    joints = tree.findall("joint")
    children = [joint.find("child").get("link") for joint in joints]
    assert len(links) == len(tree.findall("link"))
    assert len({joint.get("name") for joint in joints}) == len(joints)
    assert len(children) == len(set(children))
    roots = links - set(children)
    assert len(roots) == 1
    by_parent = {}
    for joint in joints:
        parent = joint.find("parent").get("link")
        assert parent in links
        assert joint.find("child").get("link") in links
        assert parent not in by_parent, "expected a single serial branch"
        by_parent[parent] = joint
    current = roots.pop()
    chain = []
    while current in by_parent:
        joint = by_parent.pop(current)
        chain.append(joint)
        current = joint.find("child").get("link")
    assert not by_parent, "disconnected or cyclic joints"
    assert len(chain) == len(links) - 1
    return chain


@pytest.mark.parametrize("model", ["h75", "a7_lite", "p7"])
@pytest.mark.parametrize("side", ["left", "right"])
def test_builtin_serial_model_is_well_formed(model, side):
    tree = ET.parse(builtin_path(model, side)).getroot()
    chain = serial_chain(tree)
    assert sum(joint.get("type") == "revolute" for joint in chain) == 7
    for joint in chain:
        origin = joint.find("origin")
        assert np.isfinite(vector(origin, "xyz")).all()
        assert np.isfinite(vector(origin, "rpy")).all()
        if joint.get("type") == "fixed":
            continue
        assert joint.get("type") == "revolute"
        axis = vector(joint.find("axis"), "xyz")
        assert np.linalg.norm(axis) == pytest.approx(1)
        limit = joint.find("limit")
        lower, upper = float(limit.get("lower")), float(limit.get("upper"))
        assert np.isfinite([lower, upper]).all() and lower < upper
        assert float(limit.get("velocity")) >= 0
        assert float(limit.get("effort")) >= 0
    for inertial in tree.findall("link/inertial"):
        assert float(inertial.find("mass").get("value")) > 0
        d = {
            key: float(value) for key, value in inertial.find("inertia").attrib.items()
        }
        inertia = np.array(
            [
                [d["ixx"], d["ixy"], d["ixz"]],
                [d["ixy"], d["iyy"], d["iyz"]],
                [d["ixz"], d["iyz"], d["izz"]],
            ]
        )
        eigenvalues = np.linalg.eigvalsh(inertia)
        assert eigenvalues[0] > 0
        assert eigenvalues[2] <= eigenvalues[0] + eigenvalues[1] + 1e-10


def test_h75_reference_is_pinned_to_supplied_cad():
    content = REFERENCE.read_text(encoding="utf-8").encode("utf-8")
    assert hashlib.sha256(content).hexdigest() == REFERENCE_SHA256


@pytest.mark.parametrize("side,letter", [("left", "l"), ("right", "r")])
def test_h75_preserves_cad_geometry_and_maps_raw_encoder_angles(side, letter):
    source = ET.parse(REFERENCE).getroot()
    sdk = ET.parse(builtin_path("h75", side)).getroot()
    chain = serial_chain(sdk)
    assert len(chain) == 8 and chain[-1].get("type") == "fixed"
    for index, joint in enumerate(chain, 1):
        cad = source.find(f"joint[@name='joint {letter}{index}']")
        assert joint.get("name") == f"{letter.upper()}{index}_Joint"
        expected_xyz = vector(cad.find("origin"), "xyz")
        if index == 1:
            # Keep the SDK's shoulder root; mounting is an external transform.
            expected_xyz = np.zeros(3)
        np.testing.assert_allclose(vector(joint.find("origin"), "xyz"), expected_xyz)
        np.testing.assert_allclose(
            vector(joint.find("origin"), "rpy"), vector(cad.find("origin"), "rpy")
        )
        if index <= 7:
            sign = SIGNS[side][index - 1]
            np.testing.assert_array_equal(
                vector(joint.find("axis"), "xyz"),
                sign * vector(cad.find("axis"), "xyz"),
            )
            limit, original = joint.find("limit"), cad.find("limit")
            mapped = sorted([sign * float(original.get(k)) for k in ("lower", "upper")])
            if index == 2:
                # Only the zero-side software limit may differ from the CAD.
                if side == "left":
                    mapped[1] = radians(8)
                else:
                    mapped[0] = radians(-8)
            assert [float(limit.get(k)) for k in ("lower", "upper")] == pytest.approx(
                mapped
            )
        original_link = source.find(f"link[@name='Link {letter}{index}']")
        link = sdk.find(f"link[@name='{letter.upper()}{index}_Link']")
        assert [(n.tag, n.attrib) for n in link.find("inertial")] == [
            (n.tag, n.attrib) for n in original_link.find("inertial")
        ]


@pytest.fixture
def pin():
    return pytest.importorskip("pinocchio")


@pytest.mark.parametrize("side,sign", [("left", 1), ("right", -1)])
def test_h75_joint2_targets_use_mirrored_zero_side_limit(pin, side, sign):
    from linkerbot_arm.arm.common._motion import validate_target
    from linkerbot_arm.arm.kinetix import ArmKinetix
    from linkerbot_arm.exceptions import ValidationError

    arm = SimpleNamespace(_kx=ArmKinetix.from_builtin("h75", side), _motors=[None] * 7)
    angles = [0.0] * 7
    for degrees in (0, 8, -90):
        angles[1] = radians(sign * degrees)
        validate_target(arm, angles)

    angles[1] = radians(sign * 8.001)
    with pytest.raises(ValidationError, match="Joint 1 angle .* out of range"):
        validate_target(arm, angles)


@pytest.mark.parametrize("side,letter", [("left", "l"), ("right", "r")])
@pytest.mark.parametrize("world_frame", ["urdf", "maestro"])
@pytest.mark.parametrize("tcp_offset", [[0.0, 0.0, 0.0], [0.01, -0.02, 0.03]])
def test_h75_fk_and_jacobian_match_calibrated_dual_cad(
    pin, side, letter, world_frame, tcp_offset
):
    from linkerbot_arm.arm.kinetix import ArmKinetix

    reference = pin.buildModelFromUrdf(str(REFERENCE))
    assert reference.nq == reference.nv == 14
    data = reference.createData()
    solver = ArmKinetix.from_builtin(
        "h75", side, world_frame=world_frame, tcp_offset=tcp_offset
    )
    indices = [
        reference.joints[reference.getJointId(f"joint {letter}{i}")].idx_q
        for i in range(1, 8)
    ]
    target = reference.getFrameId(f"Link {letter}8")
    shoulder = reference.getFrameId(f"Link {letter}1")
    joint2 = reference.getFrameId(f"Link {letter}2")
    pin.forwardKinematics(reference, data, np.zeros(14))
    pin.updateFramePlacements(reference, data)
    mount = data.oMf[shoulder].translation.copy()
    j2_zero = data.oMf[joint2].translation.copy()
    lower, upper = np.asarray(solver.get_joint_limits()).T
    rng = np.random.default_rng(7514)
    configs = [np.zeros(7), (lower + upper) / 2]
    configs.extend(rng.uniform(lower, upper, size=(10, 7)))
    world_rotation = Rotation.from_euler("z", np.pi / 2).as_matrix()
    for raw in configs:
        q = np.zeros(reference.nq)
        q[indices] = SIGNS[side] * raw
        pin.forwardKinematics(reference, data, q)
        pin.updateFramePlacements(reference, data)
        transform = data.oMf[target]
        expected_pos = transform.translation + transform.rotation @ tcp_offset - mount
        expected_rot = transform.rotation.copy()
        if world_frame == "maestro":
            expected_pos = world_rotation @ (expected_pos - (j2_zero - mount))
            expected_rot = world_rotation @ expected_rot @ world_rotation.T
        position, rotation = solver._forward_kinematics(raw)
        np.testing.assert_allclose(position, expected_pos, atol=1e-12)
        np.testing.assert_allclose(rotation, expected_rot, atol=1e-12)
        # Check derivatives independently; a sign applied twice breaks this.
        step = 1e-6
        numerical = np.column_stack(
            [
                (
                    solver._forward_kinematics(raw + axis * step)[0]
                    - solver._forward_kinematics(raw - axis * step)[0]
                )
                / (2 * step)
                for axis in np.eye(7)
            ]
        )
        cad_jacobian = pin.computeFrameJacobian(
            reference, data, q, target, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        )
        offset = transform.rotation @ tcp_offset
        expected_jacobian = (
            cad_jacobian[:3, indices] + np.cross(cad_jacobian[3:, indices].T, offset).T
        ) * SIGNS[side]
        if world_frame == "maestro":
            expected_jacobian = world_rotation @ expected_jacobian
        np.testing.assert_allclose(numerical, expected_jacobian, atol=2e-9)


@pytest.mark.parametrize("model", ["h75", "a7_lite", "p7"])
@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("world_frame", ["urdf", "maestro"])
def test_builtin_fk_matches_xml_and_ik_reaches_a_perturbed_target(
    pin, model, side, world_frame
):
    from linkerbot_arm.arm.kinetix import ArmKinetix

    solver = ArmKinetix.from_builtin(model, side, world_frame=world_frame)
    assert solver._model.nq == solver._model.nv == 7
    chain = serial_chain(ET.parse(builtin_path(model, side)).getroot())
    lower, upper = np.asarray(solver.get_joint_limits()).T
    rng = np.random.default_rng(714)
    for seed in rng.uniform(
        lower + 0.2 * (upper - lower), upper - 0.2 * (upper - lower), size=(4, 7)
    ):
        goal = seed + rng.uniform(-0.02, 0.02, size=7)
        expected = np.eye(4)
        index = 0
        for joint in chain:
            origin = joint.find("origin")
            fixed = np.eye(4)
            fixed[:3, :3] = Rotation.from_euler(
                "xyz", vector(origin, "rpy")
            ).as_matrix()
            fixed[:3, 3] = vector(origin, "xyz")
            expected = expected @ fixed
            if joint.get("type") == "revolute":
                moving = np.eye(4)
                moving[:3, :3] = Rotation.from_rotvec(
                    vector(joint.find("axis"), "xyz") * goal[index]
                ).as_matrix()
                expected = expected @ moving
                index += 1
        if world_frame == "urdf":
            position, rotation = solver._forward_kinematics(goal)
            np.testing.assert_allclose(position, expected[:3, 3], atol=1e-12)
            np.testing.assert_allclose(rotation, expected[:3, :3], atol=1e-12)
        target = solver.forward_kinematics(goal.tolist())
        solved = np.asarray(solver.inverse_kinematics(target, seed.tolist()))
        actual_pos, actual_rot = solver._forward_kinematics(solved)
        target_pos, target_rot = solver._forward_kinematics(goal)
        assert np.linalg.norm(actual_pos - target_pos) <= 1e-4
        assert Rotation.from_matrix(actual_rot @ target_rot.T).magnitude() <= 1e-4
        assert np.all(solved >= lower - 1e-9) and np.all(solved <= upper + 1e-9)
