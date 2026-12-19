"""Read SocketCAN link flags and exchange bounded identity requests."""

from __future__ import annotations

import time
from pathlib import Path

import can

from .contracts import ArmModel, DiscoveryFailure

_SYSFS = Path("/sys/class/net")
_ARPHRD_CAN = 280
_IFF_UP = 0x1


def enumerate_channels(
    requested: tuple[str, ...] | None,
) -> tuple[tuple[str, ...], tuple[DiscoveryFailure, ...]]:
    selected = (
        tuple(sorted(path.name for path in _SYSFS.iterdir()))
        if requested is None
        else requested
    )
    active = []
    failures = []
    for name in selected:
        link = _SYSFS / name
        try:
            if int((link / "type").read_text()) != _ARPHRD_CAN:
                if requested is not None:
                    failures.append(
                        DiscoveryFailure(name, "not_can", "not a SocketCAN interface")
                    )
                continue
            flags = int((link / "flags").read_text(), 0)
        except (OSError, ValueError) as error:
            if requested is not None or not isinstance(error, FileNotFoundError):
                failures.append(
                    DiscoveryFailure(name, "interface_unavailable", str(error))
                )
            continue
        if not flags & _IFF_UP:
            failures.append(
                DiscoveryFailure(
                    name, "interface_down", "enable this interface before discovery"
                )
            )
            continue
        active.append(name)
    return tuple(active), tuple(failures)


class ScanTimeout(TimeoutError):
    """The scan exhausted its total deadline."""


class SocketCANProbe:
    """Temporary SocketCAN connection with no control or interface writes."""

    def __init__(self, channel: str) -> None:
        self._bus = can.Bus(
            channel=channel,
            interface="socketcan",
            receive_own_messages=False,
            ignore_config=True,
        )

    def close(self) -> None:
        self._bus.shutdown()

    def check(
        self, model: ArmModel, joint: int, *, timeout_s: float, deadline: float
    ) -> bool:
        extended = model == "a7lite"
        if extended:
            # Same Type17 register read and response address as A7 Lite startup.
            tx_id, rx_id = 0x1100FD00 | joint, 0x110000FD | (joint << 8)
            request = b"\x16\x70" + bytes(6)
        elif model == "p7":
            # P7 V2 firmware version: Flash parameter read; no Flash write.
            tx_id = rx_id = 0x600 + joint
            request = b"\x67\x0a\x00\x00\x00\x00\x04\x76"
        else:
            tx_id = rx_id = joint
            request = b"\x01" if model == "a7" else b"\x02"

        for _ in range(32):
            if time.monotonic() >= deadline:
                raise ScanTimeout("scan timed out before sending a probe")
            if self._bus.recv(timeout=0.0) is None:
                break
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise ScanTimeout("scan timed out before sending a probe")
        self._bus.send(
            can.Message(arbitration_id=tx_id, data=request, is_extended_id=extended),
            timeout=min(timeout_s, remaining),
        )
        reply_deadline = min(deadline, time.monotonic() + timeout_s)
        while (remaining := reply_deadline - time.monotonic()) > 0:
            reply = self._bus.recv(timeout=remaining)
            if reply is None:
                break
            if (
                reply.is_extended_id != extended
                or reply.arbitration_id != rx_id
                or reply.is_error_frame
                or reply.is_remote_frame
                or reply.is_fd
                or reply.dlc != len(reply.data)
            ):
                continue
            data = reply.data
            if extended:
                matches = len(data) == 8 and data[:2] == request[:2]
            elif model == "p7":
                matches = (
                    len(data) == 8
                    and data[:2] == bytes((joint, 0x0A))
                    and data[6:] == b"\x00\xff"
                )
            else:
                matches = (
                    len(data) >= (5 if model == "a7" else 7) and data[:1] == request
                )
            if matches:
                return True
        if time.monotonic() >= deadline:
            raise ScanTimeout("scan timed out while waiting for an identity response")
        return False
