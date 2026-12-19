"""Exercise discovery wire matching and endpoint selection without CAN hardware."""

from collections import deque

import can
import pytest

from linkerbot_arm import (
    DiscoveryConfig,
    DiscoveryError,
    ValidationError,
    discover_arms,
)
from linkerbot_arm.discovery import _socketcan


def _reply(arb_id, payload, *, extended=False, **kwargs):
    return can.Message(
        arbitration_id=arb_id, is_extended_id=extended, data=payload, **kwargs
    )


def _identity(request, joints):
    arb, data = request.arbitration_id, bytes(request.data)
    if request.is_extended_id:
        motor = arb & 0xFF
        assert arb == 0x1100FD00 | motor and data == bytes.fromhex("1670000000000000")
        if joints.get(motor) == "a7lite":
            return _reply(0x110000FD | motor << 8, data[:2] + bytes(6), extended=True)
    elif arb >= 0x600:
        motor = arb - 0x600
        assert data == bytes.fromhex("670a000000000476")
        if joints.get(motor) == "p7":
            return _reply(arb, bytes([motor, 0x0A, 1, 2, 3, 4, 0, 0xFF]))
    else:
        assert data in (b"\x01", b"\x02")
        if joints.get(arb) == "a7" and data == b"\x01":
            return _reply(arb, data + b"\x01\x02\x03\x04")
        if joints.get(arb) == "h75" and data == b"\x02":
            return _reply(arb, data + b"\x01\x02\x03\x04\x05\x06")


def _joints(model, side="left"):
    first = 61 if side == "left" else 51
    return {
        joint: ("a7" if model == "p7" and index < 5 else model)
        for index, joint in enumerate(range(first, first + 7))
    }


@pytest.fixture
def rig(tmp_path, monkeypatch):
    replies = {}
    links = {}
    opened, closed = [], []
    monkeypatch.setattr(_socketcan, "_SYSFS", tmp_path)

    def register(
        channel, responder=None, *, flags="0x1", link_type=280, fail_close=False
    ):
        path = tmp_path / channel
        path.mkdir()
        (path / "type").write_text(str(link_type))
        (path / "flags").write_text(flags)
        # A CAN device can be administratively UP with operstate "unknown".
        (path / "operstate").write_text("unknown")
        replies[channel] = responder
        links[channel] = fail_close

    class FakeBus:
        def __init__(self, *, channel, interface, receive_own_messages, ignore_config):
            assert (
                interface == "socketcan" and not receive_own_messages and ignore_config
            )
            self.channel = channel
            self.rx = deque()
            opened.append(channel)

        def send(self, request, *, timeout):
            assert timeout > 0
            responder = replies[self.channel]
            if isinstance(responder, dict):
                result = _identity(request, responder)
            else:
                result = responder(request) if responder is not None else None
            if result:
                self.rx.extend(result if isinstance(result, tuple) else (result,))

        def recv(self, *, timeout):
            return self.rx.popleft() if self.rx else None

        def shutdown(self):
            closed.append(self.channel)
            if links[self.channel]:
                raise can.CanError("shutdown failed")

    monkeypatch.setattr(_socketcan.can, "Bus", FakeBus)
    return register, opened, closed


@pytest.mark.parametrize("model", ["a7", "a7lite", "p7", "h75"])
def test_all_models_and_sides_on_same_channel(rig, model):
    register, opened, closed = rig
    register("arm_can", _joints(model) | _joints(model, "right"))
    report = discover_arms()
    assert [
        (c.model, c.side, c.channel, len(c.joint_ids))
        for c in report.verified_candidates
    ] == [
        (model, "left", "arm_can", 7),
        (model, "right", "arm_can", 7),
    ]
    assert report.require_one(side="right").model == model
    with pytest.raises(DiscoveryError, match="found 2"):
        report.require_one()
    assert opened == closed == ["arm_can"]


def test_down_links_are_reported_but_never_opened(rig):
    register, opened, closed = rig
    register("can0", _joints("h75"), flags="0x80")
    register("can1", _joints("h75", "right"), flags="0x81")
    register("eth0", link_type=1)
    report = discover_arms()
    assert report.require_one().channel == "can1"
    assert [(f.channel, f.code) for f in report.failures] == [
        ("can0", "interface_down")
    ]
    assert opened == closed == ["can1"]
    report = discover_arms(DiscoveryConfig(channels=("can1",)))
    assert not report.failures


def test_later_same_side_is_not_hidden_and_explicit_channel_disambiguates(rig):
    register, opened, _ = rig
    register("can0", _joints("p7") | _joints("p7", "right"))
    register("can1", _joints("a7"))
    report = discover_arms()
    assert opened == ["can0", "can1"]
    with pytest.raises(DiscoveryError, match=r"can0/left.*can1/left"):
        report.require_one(side="left")
    assert (
        discover_arms(DiscoveryConfig(channels=("can1",))).require_one().model == "a7"
    )


def test_p7_missing_distal_joints_is_not_classified_as_a7(rig):
    register, _, _ = rig
    joints = _joints("p7")
    del joints[66], joints[67]
    register("can0", joints)
    report = discover_arms()
    assert not report.verified_candidates
    assert report.candidates[0].model is None
    with pytest.raises(
        DiscoveryError, match="no identification response from J6 or J7"
    ):
        report.require_one(side="left")


def test_single_distal_reply_cannot_hide_a_missing_joint(rig):
    register, _, _ = rig
    joints = _joints("p7")
    del joints[66], joints[62]
    register("can0", joints)
    report = discover_arms()
    candidate = report.candidates[0]
    assert candidate.model == "p7"
    assert candidate.problems == ("missing responses: J2, J6",)
    with pytest.raises(DiscoveryError, match="unverified"):
        candidate.create_arm()


def test_rejects_other_motor_register_wrong_terminator_and_canfd(rig):
    register, _, _ = rig

    def noisy(request):
        motor = request.arbitration_id & 0xFF
        if request.is_extended_id:
            return (
                _reply(
                    0x110000FD | ((motor + 1) << 8),
                    bytes.fromhex("1670000000000000"),
                    extended=True,
                ),
                _reply(
                    0x110000FD | motor << 8,
                    bytes.fromhex("1770000000000000"),
                    extended=True,
                ),
                _reply(
                    0x110000FD | motor << 8,
                    bytes.fromhex("1670000000000000"),
                    extended=True,
                    is_fd=True,
                ),
            )
        if request.arbitration_id >= 0x600:
            return _reply(
                request.arbitration_id, bytes([motor, 0x0A, 1, 2, 3, 4, 0, 0])
            )
        return _reply(request.arbitration_id, request.data + b"\x01")

    register("can0", noisy)
    assert not discover_arms().candidates


def test_conflicting_j6_and_j7_are_never_selected(rig):
    register, _, _ = rig
    register("can0", _joints("a7") | {66: "p7"})
    report = discover_arms()
    with pytest.raises(DiscoveryError, match="conflicting responses from J6/J7"):
        report.require_one()


def test_scan_deadline_cannot_return_an_apparently_unique_match(rig, monkeypatch):
    register, opened, closed = rig
    register("can0", _joints("p7"))
    clock = iter((0.0, 0.0, 0.0, 0.0, 0.1, 0.1, 0.1, 0.1))
    monkeypatch.setattr(_socketcan.time, "monotonic", lambda: next(clock, 0.1))
    report = discover_arms(DiscoveryConfig(total_timeout_s=0.03))
    assert not report.complete
    assert opened == closed == ["can0"]
    with pytest.raises(DiscoveryError, match="scan_timeout"):
        report.require_one()


def test_probe_cleanup_failure_blocks_automatic_selection(rig):
    register, _, closed = rig
    register("can0", _joints("h75"), fail_close=True)
    register("can1", _joints("h75", "right"))
    report = discover_arms()
    assert closed == ["can0", "can1"]
    assert len(report.verified_candidates) == 1
    with pytest.raises(DiscoveryError, match="cleanup_failed"):
        report.require_one(side="right")


@pytest.mark.parametrize("value", [(), ("can0", "can0"), ("../can0",), ("",), "can0"])
def test_invalid_channel_filters_rejected(value):
    with pytest.raises(ValidationError):
        DiscoveryConfig(channels=value)


def test_create_arm_uses_the_selected_endpoint(rig, monkeypatch):
    import linkerbot_arm.arm

    register, _, _ = rig
    register("can2", _joints("p7", "right"))
    monkeypatch.setattr(linkerbot_arm.arm, "P7", lambda **kwargs: kwargs)
    candidate = discover_arms().require_one()
    assert candidate.create_arm(world_frame="maestro") == {
        "side": "right",
        "interface_name": "can2",
        "world_frame": "maestro",
        "tcp_offset": [0.0, 0.0, 0.0],
    }
