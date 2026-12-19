"""Identify A7, A7 Lite, P7 and H75 arms on existing SocketCAN links."""

from __future__ import annotations

import time

import can

from linkerbot_arm.exceptions import ValidationError

from ._socketcan import ScanTimeout, SocketCANProbe, enumerate_channels
from .contracts import (
    JOINT_IDS,
    ArmModel,
    ArmSide,
    DiscoveryCandidate,
    DiscoveryConfig,
    DiscoveryFailure,
    DiscoveryReport,
)

_MODELS: tuple[ArmModel, ...] = ("a7lite", "p7", "a7", "h75")


def _identify(
    probe: SocketCANProbe,
    channel: str,
    side: ArmSide,
    *,
    timeout_s: float,
    deadline: float,
) -> DiscoveryCandidate | None:
    def check(model: ArmModel, joint: int) -> bool:
        return probe.check(model, joint, timeout_s=timeout_s, deadline=deadline)

    ids = JOINT_IDS[side]
    evidence = {
        model: tuple(joint for joint in ids[5:] if check(model, joint))
        for model in _MODELS
    }
    detected = tuple(model for model in _MODELS if evidence[model])
    if len(detected) > 1:
        return DiscoveryCandidate(
            channel,
            side,
            None,
            (),
            (f"conflicting responses from J6/J7: {', '.join(detected)}",),
        )
    if not detected:
        # J1 is useful for diagnosing an incomplete arm, but A7 and P7
        # share its protocol. Never infer a complete arm from proximal axes.
        hints = tuple(
            model for model in ("a7lite", "a7", "h75") if check(model, ids[0])
        )
        if not hints:
            return None
        model = hints[0] if len(hints) == 1 and hints[0] != "a7" else None
        return DiscoveryCandidate(
            channel,
            side,
            model,
            (ids[0],),
            ("no identification response from J6 or J7",),
        )

    model = detected[0]
    proximal = "a7" if model == "p7" else model
    verified = (
        tuple(joint for joint in ids[:5] if check(proximal, joint)) + evidence[model]
    )
    missing = [
        f"J{index}" for index, joint in enumerate(ids, 1) if joint not in verified
    ]
    problems = (f"missing responses: {', '.join(missing)}",) if missing else ()
    return DiscoveryCandidate(channel, side, model, verified, problems)


def discover_arms(config: DiscoveryConfig | None = None) -> DiscoveryReport:
    """Scan active links with read requests only. Close all probes before return."""
    if config is not None and not isinstance(config, DiscoveryConfig):
        raise ValidationError("config must be a DiscoveryConfig")
    config = config or DiscoveryConfig()
    start = time.monotonic()
    deadline = start + config.total_timeout_s
    try:
        channels, enumeration_failures = enumerate_channels(config.channels)
    except OSError as error:
        return DiscoveryReport(
            (),
            (),
            (DiscoveryFailure(None, "enumeration_failed", str(error)),),
            time.monotonic() - start,
            False,
        )

    failures = list(enumeration_failures)
    complete = not any(item.code == "interface_unavailable" for item in failures)
    candidates = []
    for channel in channels:
        if time.monotonic() >= deadline:
            failures.append(
                DiscoveryFailure(channel, "scan_timeout", "channel was not scanned")
            )
            complete = False
            break
        probe = None
        hits = []
        closed = True
        try:
            probe = SocketCANProbe(channel)
            for side in ("left", "right"):
                candidate = _identify(
                    probe,
                    channel,
                    side,
                    timeout_s=config.response_timeout_s,
                    deadline=deadline,
                )
                if candidate is not None:
                    hits.append(candidate)
        except ScanTimeout as error:
            failures.append(DiscoveryFailure(channel, "scan_timeout", str(error)))
            complete = False
        except (OSError, can.CanError) as error:
            failures.append(DiscoveryFailure(channel, "probe_failed", str(error)))
            complete = False
        finally:
            if probe is not None:
                try:
                    probe.close()
                except (OSError, can.CanError) as error:
                    failures.append(
                        DiscoveryFailure(channel, "cleanup_failed", str(error))
                    )
                    complete = closed = False
        if closed:
            candidates.extend(hits)
        if time.monotonic() >= deadline and not complete:
            break
    return DiscoveryReport(
        channels, tuple(candidates), tuple(failures), time.monotonic() - start, complete
    )
