"""Reproducible CPU/polling benchmark without CAN hardware or motion.

Run with the SDK installed, or use PYTHONPATH to compare source revisions.
The decoder case includes seven-subscriber fan-out and legacy state updates.
The polling case uses asynchronous delayed replies, without a TX rate limit.
Neither case establishes a physical CAN or ROS 2 feedback frequency.
"""

import argparse
import cProfile
import heapq
import json
import logging
import math
import platform
import statistics
import struct
import threading
import time
from collections import Counter
from pathlib import Path
from unittest.mock import patch

import can
import pydantic
from linkerbot_transport.can import CANTransport
from linkerbot_transport.testing import FakeDispatcher

import linkerbot_arm
from linkerbot_arm._transport import can as managed
from linkerbot_arm._transport.reception import feedback_received_at, reception_time
from linkerbot_arm.arm.a7.motor import A7Motor, SensorType
from linkerbot_arm.arm.a7_lite.motor import A7liteMotor
from linkerbot_arm.arm.h75.motor import H75Motor
from linkerbot_arm.arm.h75.motor import SensorType as H75SensorType
from linkerbot_arm.arm.p7.motor_v2 import MotorV2
from linkerbot_arm.periodic import scheduler_for
from linkerbot_arm.relay import DataRelay


class ReplyDispatcher:
    def __init__(self, delay_s=0, payload=struct.pack("<f", 0.25)):
        self.callbacks = []
        self.counts = Counter()
        self.delay_s = delay_s
        self.payload = payload
        self._condition = threading.Condition()
        self._pending = []
        self._sequence = 0
        self._closed = False
        self._worker = threading.Thread(target=self._run, name="Benchmark.replies")
        self._worker.start()

    def subscribe(self, callback):
        self.callbacks.append(callback)

    def send(self, message):
        with self._condition:
            self._sequence += 1
            heapq.heappush(
                self._pending,
                (time.monotonic() + self.delay_s, self._sequence, message),
            )
            self._condition.notify()

    def _run(self):
        with self._condition:
            while not self._closed:
                if not self._pending:
                    self._condition.wait()
                    continue
                due, _, message = self._pending[0]
                remaining = due - time.monotonic()
                if remaining > 0:
                    self._condition.wait(remaining)
                    continue
                heapq.heappop(self._pending)
                self._condition.release()
                try:
                    reply = can.Message(
                        arbitration_id=message.arbitration_id,
                        is_extended_id=False,
                        data=message.data + self.payload,
                    )
                    with reception_time(time.monotonic()):
                        for callback in self.callbacks:
                            callback(reply)
                    self.counts[(message.arbitration_id, message.data[0])] += 1
                finally:
                    self._condition.acquire()

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify()
        self._worker.join(2)
        if self._worker.is_alive():
            raise RuntimeError("benchmark reply worker failed to stop")


def decoder_case(kind, frames):
    dispatcher = type("Dispatcher", (), {"subscribe": lambda self, cb: None})()
    motors = [kind(mid, dispatcher) for mid in range(61, 68)]
    messages = []
    for mid in range(61, 68):
        if kind in (A7Motor, H75Motor):
            sensors = H75SensorType if kind is H75Motor else SensorType
            for cmd in (
                sensors.POSITION,
                sensors.VELOCITY,
                sensors.CURRENT if kind is H75Motor else sensors.TORQUE,
            ):
                motors[mid - 61]._get_relay(cmd)
                messages.append(
                    can.Message(
                        arbitration_id=mid,
                        is_extended_id=False,
                        data=bytes([cmd])
                        + (
                            struct.pack(">i", 1 << 22)
                            if kind is H75Motor
                            else struct.pack("<f", 0.25)
                        ),
                    )
                )
        elif kind is A7liteMotor:
            messages.append(
                can.Message(
                    arbitration_id=0x020000FD | (mid << 8),
                    is_extended_id=True,
                    data=bytes.fromhex("800080008000012c"),
                )
            )
        else:
            messages.append(
                can.Message(
                    arbitration_id=mid,
                    is_extended_id=False,
                    data=bytes.fromhex("018000800800001e"),
                )
            )
    callbacks = tuple(motor._on_message for motor in motors)
    repeats = max(1, frames // len(messages))
    measurements = []
    for _ in range(5):
        started = time.process_time()
        for _ in range(repeats):
            for message in messages:
                with reception_time(time.monotonic()):
                    for callback in callbacks:
                        callback(message)
        measurements.append(
            (time.process_time() - started) * 1e6 / (repeats * len(messages))
        )
    return {
        "cpu_us_per_frame_median": statistics.median(measurements),
        "samples_us": measurements,
    }


def relay_case(frames):
    relay = DataRelay()

    def send():
        relay.push(b"response")

    def notify():
        pass

    measurements = []
    for _ in range(5):
        started = time.process_time()
        for _ in range(frames):
            pending = relay.try_request(send, notify)
            assert pending.done and pending.result() == b"response"
        measurements.append((time.process_time() - started) * 1e6 / frames)
    return {
        "cpu_us_per_request_median": statistics.median(measurements),
        "samples_us": measurements,
    }


def polling_case(kind, rate_hz, delay_s, duration_s):
    h75 = kind is H75Motor
    sensors = H75SensorType if h75 else SensorType
    payload = struct.pack(">i", 1 << 22) if h75 else struct.pack("<f", 0.25)
    dispatcher = ReplyDispatcher(delay_s, payload)
    motors = [kind(mid, dispatcher) for mid in range(61, 68)]
    intervals = {
        cmd: 1 / rate_hz
        for cmd in (
            sensors.POSITION,
            sensors.VELOCITY,
            sensors.CURRENT if h75 else sensors.TORQUE,
        )
    }
    try:
        for motor in motors:
            motor.start_polling(intervals)
        time.sleep(0.1)  # Warm up all tasks before counting.
        before = dispatcher.counts.copy()
        started, cpu_started = time.monotonic(), time.process_time()
        time.sleep(duration_s)
        elapsed, cpu_s = time.monotonic() - started, time.process_time() - cpu_started
        counts = dispatcher.counts.copy()
        rates = [
            (counts[key] - before[key]) / elapsed
            for key in ((mid, cmd) for mid in range(61, 68) for cmd in intervals)
        ]
        return {
            "model": "h75" if h75 else "a7",
            "fields": "angle,velocity,current" if h75 else "angle,velocity,torque",
            "configured_field_hz": rate_hz,
            "reply_delay_ms": delay_s * 1000,
            "min_field_hz": min(rates),
            "median_field_hz": statistics.median(rates),
            "max_field_hz": max(rates),
            "cpu_ms_per_second": cpu_s / elapsed * 1000,
        }
    finally:
        scheduler_for(dispatcher).close()
        dispatcher.close()


def managed_receive_case(model, rate_hz, duration_s, admission_hold_s=0):
    """Exercise the real route queue, RX worker and all seven motor decoders."""
    backends = []

    def transport(name, backend, **options):
        def create(on_error):
            dispatcher = FakeDispatcher(on_error)
            backends.append(dispatcher)
            return dispatcher

        return CANTransport(name, backend, dispatcher_factory=create, **options)

    with patch.object(managed, "CANTransport", transport):
        adapter = managed.ManagedCANDispatcher("virtual", "virtual", model, "left")
    counts, latencies = Counter(), []
    fields = {
        SensorType.POSITION: "angle",
        SensorType.VELOCITY: "velocity",
        SensorType.TORQUE: "torque",
    }
    done = threading.Event()
    rounds = max(1, round(rate_hz * duration_s))
    messages = []
    kinds = [A7liteMotor] * 7 if model == "a7_lite" else [A7Motor] * 7
    if model == "p7":
        kinds[-2:] = [MotorV2] * 2
    elif model == "h75":
        kinds = [H75Motor] * 7
    try:
        motors = [kind(mid, adapter) for mid, kind in zip(range(61, 68), kinds)]
        for motor in motors:
            mid = motor._id
            if isinstance(motor, H75Motor):
                for cmd in (
                    H75SensorType.POSITION,
                    H75SensorType.VELOCITY,
                    H75SensorType.CURRENT,
                ):
                    # H75 converts IQ24 on the periodic worker, not RX. Count
                    # validated relay deliveries here; polling covers conversion.
                    motor._get_relay(cmd).set_sink(
                        lambda data, mid=mid, cmd=cmd: counts.update(((mid, cmd),))
                    )
                    messages.append(
                        can.Message(
                            arbitration_id=mid,
                            is_extended_id=False,
                            data=bytes([cmd]) + struct.pack(">i", 1 << 22),
                        )
                    )
            elif isinstance(motor, A7Motor):
                for cmd in (
                    SensorType.POSITION,
                    SensorType.VELOCITY,
                    SensorType.TORQUE,
                ):
                    motor._get_relay(cmd)
                    messages.append(
                        can.Message(
                            arbitration_id=mid,
                            is_extended_id=False,
                            data=bytes([cmd]) + struct.pack("<f", 0.25),
                        )
                    )
            elif isinstance(motor, A7liteMotor):
                messages.append(
                    can.Message(
                        arbitration_id=0x020000FD | (mid << 8),
                        is_extended_id=True,
                        data=bytes.fromhex("800080008000012c"),
                    )
                )
            else:
                messages.append(
                    can.Message(
                        arbitration_id=mid,
                        is_extended_id=False,
                        data=bytes.fromhex("018000800800001e"),
                    )
                )

        def observe(message):
            latencies.append((time.monotonic() - feedback_received_at()) * 1e6)
            mid = (
                (message.arbitration_id >> 8) & 0xFF
                if message.is_extended_id
                else message.arbitration_id
            )
            if isinstance(motors[mid - 61], H75Motor):
                pass  # Counted at validated relay delivery above.
            elif isinstance(motors[mid - 61], A7Motor):
                field = fields[message.data[0]]
                if (
                    getattr(motors[mid - 61]._feedback, field + "_received_at")
                    == feedback_received_at()
                ):
                    counts[(mid, message.data[0])] += 1
            else:
                for cmd in (
                    SensorType.POSITION,
                    SensorType.VELOCITY,
                    SensorType.TORQUE,
                ):
                    field = fields[cmd]
                    if (
                        getattr(motors[mid - 61]._feedback, field + "_received_at")
                        == feedback_received_at()
                    ):
                        counts[(mid, cmd)] += 1
            if len(latencies) == rounds * len(messages):
                done.set()

        adapter.subscribe(observe)
        started, cpu_started = time.monotonic(), time.process_time()
        period = 1 / rate_hz
        due, late_ticks = started, 0
        for _ in range(rounds):
            remaining = due - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            elif remaining < -period:
                late_ticks += 1
                due = (
                    time.monotonic()
                )  # Do not hide a slow producer with catch-up bursts.
            if admission_hold_s:
                # Controlled lock contention, not an observed hardware delay.
                # Model slow TX admission while CAN input continues independently.
                with adapter._lock:
                    for message in messages:
                        backends[0].emit(message)
                    time.sleep(admission_hold_s)
            else:
                for message in messages:
                    backends[0].emit(message)
            due += period
        drained = done.wait(2)
        elapsed = max(time.monotonic() - started, rounds * period)
        cpu_s = time.process_time() - cpu_started
        latency = sorted(latencies)
        health = adapter._route.get_health()
        return {
            "model": model,
            "measurement_stage": "validated register relay; IQ24 conversion in polling"
            if model == "h75"
            else "decoded immutable feedback",
            "synthetic_tx_admission_hold_ms": admission_hold_s * 1000,
            "offered_field_hz": rate_hz,
            "processed_frames": len(latencies),
            "offered_frames": rounds * len(messages),
            "all_frames_drained": drained,
            "producer_late_ticks": late_ticks,
            "min_field_hz": min(
                counts[(mid, cmd)]
                for mid in range(61, 68)
                for cmd in (
                    (
                        H75SensorType.POSITION,
                        H75SensorType.VELOCITY,
                        H75SensorType.CURRENT,
                    )
                    if model == "h75"
                    else (SensorType.POSITION, SensorType.VELOCITY, SensorType.TORQUE)
                )
            )
            / elapsed,
            "cpu_ms_per_second": cpu_s / elapsed * 1000,
            "receive_to_decode_p50_us": statistics.median(latency) if latency else None,
            "receive_to_decode_p99_us": latency[
                min(len(latency) - 1, int(len(latency) * 0.99))
            ]
            if latency
            else None,
            "receive_to_decode_max_us": max(latency) if latency else None,
            "queue_overflows": health.overflows,
        }
    finally:
        adapter.stop()


def paced_polling_case(rate_hz, duration_s):
    """Keep the real FIFO/TX worker/300 us pacing; fake only physical CAN I/O."""
    backends = []

    def transport(name, backend, **options):
        def create(on_error):
            dispatcher = FakeDispatcher(on_error)
            send_now = dispatcher.send_now

            def reply(message):
                send_now(message)
                dispatcher.emit(
                    can.Message(
                        arbitration_id=message.arbitration_id,
                        is_extended_id=False,
                        data=message.data + struct.pack("<f", 0.25),
                    )
                )

            dispatcher.send_now = reply
            backends.append(dispatcher)
            return dispatcher

        return CANTransport(name, backend, dispatcher_factory=create, **options)

    with patch.object(managed, "CANTransport", transport):
        adapter = managed.ManagedCANDispatcher("virtual", "virtual", "a7", "left")
    counts = Counter()

    def observe(message):
        counts[(message.arbitration_id, message.data[0])] += 1

    adapter.subscribe(observe)
    motors = [A7Motor(mid, adapter) for mid in range(61, 68)]
    intervals = {
        cmd: 1 / rate_hz
        for cmd in (SensorType.POSITION, SensorType.VELOCITY, SensorType.TORQUE)
    }
    try:
        for motor in motors:
            motor.start_polling(intervals)
        time.sleep(0.1)
        before = counts.copy()
        started = time.monotonic()
        time.sleep(duration_s)
        elapsed = time.monotonic() - started
        after = counts.copy()
        health = adapter._tx.get_health()
        rates = [
            (after[(mid, cmd)] - before[(mid, cmd)]) / elapsed
            for mid in range(61, 68)
            for cmd in intervals
        ]
        return {
            "model": "a7",
            "configured_field_hz": rate_hz,
            "send_interval_us": adapter.SEND_INTERVAL_S * 1e6,
            "min_field_hz": min(rates),
            "median_field_hz": statistics.median(rates),
            "max_field_hz": max(rates),
            "pending_tx_frames": health.pending_total,
            "oldest_pending_age_ms": health.oldest_pending_age_s * 1000
            if health.oldest_pending_age_s is not None
            else None,
            "rejected_full": health.rejected_full,
        }
    finally:
        scheduler_for(adapter).close()
        adapter.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=int, default=30000)
    parser.add_argument("--seconds", type=float, default=2)
    parser.add_argument("--output")
    parser.add_argument(
        "--admission-hold-ms",
        type=float,
        default=0,
        help="Synthetic TX lock hold per managed RX tick; no hardware involved",
    )
    parser.add_argument(
        "--managed-rx",
        action="store_true",
        help="Also replay 400 Hz through managed transport",
    )
    parser.add_argument(
        "--paced-polling",
        action="store_true",
        help="Also measure queries with real 300 us TX pacing",
    )
    parser.add_argument("--profile", help="Optional cProfile output for CPU cases")
    args = parser.parse_args()
    if (
        args.frames < 1
        or not math.isfinite(args.seconds)
        or args.seconds <= 0
        or not math.isfinite(args.admission_hold_ms)
        or args.admission_hold_ms < 0
    ):
        parser.error("frames and seconds must be finite and positive")
    profile = cProfile.Profile() if args.profile else None
    result = {
        "python": platform.python_version(),
        "sdk_source": str(Path(linkerbot_arm.__file__).resolve()),
        "python_can": can.__version__,
        "pydantic": pydantic.__version__,
        "platform": platform.platform(),
        "scope": "software simulation; no physical CAN bandwidth, firmware or ROS; TX pacing only in paced_polling",
    }
    if profile:
        profile.enable()
    result["decoders"] = {
        kind.__name__: decoder_case(kind, args.frames)
        for kind in (A7Motor, A7liteMotor, MotorV2, H75Motor)
    }
    result["relay"] = relay_case(args.frames)
    if profile:
        profile.disable()
        profile.dump_stats(args.profile)
    result["polling"] = [
        polling_case(kind, rate, delay, args.seconds)
        for kind in (A7Motor, H75Motor)
        for rate in (200, 400)
        for delay in (0.0003, 0.001)
    ]
    if args.managed_rx:
        result["managed_receive"] = [
            managed_receive_case(
                model, 400, args.seconds, args.admission_hold_ms / 1000
            )
            for model in ("a7", "a7_lite", "p7", "h75")
        ]
    if args.paced_polling:
        # The overload case intentionally exercises queue rejection. Record it
        # in health counters without flooding stderr with repeated tracebacks.
        with patch.object(
            logging.getLogger("linkerbot_arm.periodic"), "level", logging.CRITICAL
        ):
            result["paced_polling"] = [
                paced_polling_case(rate, min(args.seconds, 1.0))
                for rate in (100, 200, 400)
            ]
    output = json.dumps(result, indent=2)
    if args.output:
        with open(args.output, "w") as stream:
            stream.write(output + "\n")
    print(output)


if __name__ == "__main__":
    main()
