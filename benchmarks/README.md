# Feedback pipeline benchmark

`feedback_pipeline.py` compares CPU cost and effective feedback rates without
opening a CAN interface, enabling a drive, or moving an arm. Install the SDK
and its transport dependency first, then run from the repository root:

```bash
python benchmarks/feedback_pipeline.py --seconds 3 --managed-rx --paced-polling --output after.json
```

Use the **same Python interpreter, dependency versions, script and machine** to
compare revisions. Run benchmarks sequentially with tests and other workloads
stopped. `PYTHONPATH=/path/to/baseline/src` selects an extracted baseline source
tree without changing the working checkout. The JSON records the imported SDK
path, Python, python-can and Pydantic versions. Keep raw JSON for both runs;
short runs measure local behavior, not sustained real-time guarantees.

The cases deliberately separate different limits:

- `decoders`: five CPU-time samples per model, including seven motor callbacks
  per frame and reception-time scope. A7 also pushes its register relay; its
  legacy state conversion happens in the polling case. Lite and P7 V2 create
  legacy models directly in their decoders. V2 here uses seven V2 subscribers
  to measure decoder fan-out; the managed P7 case uses the real 5+2 motor mix.
- `relay`: nonblocking request, synchronous reply, notification and result
  consumption. Reports the median CPU cost of five samples.
- `polling`: seven A7 or H75 motors, three independent fields, asynchronous
  0.3 ms / 1 ms replies and configured 200 / 400 Hz. Reports the minimum,
  median and maximum field rates across all 21 joint-field pairs. There is no
  physical TX pacing or bandwidth constraint in this case. H75's third field
  is **current in amperes**, not torque.
- `--managed-rx`: 400 Hz replay through the real managed transport, route
  queue, RX worker and seven motor decoders for A7, Lite, P7 and H75. For the
  first three models a field only
  counts if the immutable sample retains that frame's original reception
  time. Reports queue overflows and reception-to-decoder latency. The fake
  backend bypasses physical CAN; A7's 8400 incoming frames/s do not establish
  that its query/reply protocol can carry that traffic on a real bus. H75
  counts validated IQ24 register relay deliveries; its state conversion on
  the periodic worker is covered by `polling`, not by this replay latency.
- `--admission-hold-ms 1 --managed-rx`: hold the shared TX admission lock for
  an artificial 1 ms on each replay tick. This deterministically exposes RX
  lock contention and allows comparisons across all four models. It is a
  synthetic software experiment, not a measurement of a real enqueue delay.
- `--paced-polling`: A7 queries through the real FIFO, TX worker and unchanged
  300 µs send pacing, with immediate fake backend replies. Measures 100 / 200 /
  400 Hz settings for up to one second each, including effective field rates,
  pending frames, oldest pending age and queue rejections. This isolates the
  software transmission limit; it still excludes physical bus/firmware delays.

`--profile cpu.prof` profiles CPU cases only. Profiling substantially increases
the measured cost; do not compare those timings with unprofiled timings:

```bash
python benchmarks/feedback_pipeline.py --profile cpu.prof
python -c 'import pstats; pstats.Stats("cpu.prof").strip_dirs().sort_stats("tottime").print_stats(25)'
```

## Hardware acceptance

For each arm, use the same firmware, protocol, bus bitrate, adapter, joint IDs,
control traffic and feedback settings as the C++ reference. Count actual new
feedback for **every joint and field**, and report the minimum rate, reception
age and gap percentiles, CPU use, queue depth/age and drops over a sustained
run. An unchanged numeric value may be a valid new measurement; determine
updates from actual frames or field reception times, not value changes.

ROS publication rate, getter call rate and unique combined-message timestamps
are separate metrics. Verify ROS age and publication latency after SDK testing;
the oldest-field timestamp is not the update rate of all fields. H75 torque
acceptance requires a supported, calibrated torque measurement first.

With **independent A7 float-register polling**, one minimum-sized standard CAN query is 1 data
byte and its float reply needs at least 5 data bytes. Including intermission
and excluding bit stuffing, the exchange is at least 55 + 87 = 142 bits.
Twenty-one exchanges at 400 Hz need at least 1.193 Mbit/s. On a **single
1 Mbit/s classic CAN bus**, this particular exchange format cannot meet that
rate even before control traffic. A C++ result using other framing, batching,
bitrate, multiple buses or different motors requires a matching comparison.


The paced-query result above deliberately measures independent A7 register
reads for comparison with earlier builds. The current A7 and P7 V1 group
default in verified PP mode uses a zero-current `0x08` request for complete
position, velocity and torque feedback. A fresh measured `0x0A` control reply
can take the place of a query. Failure of the startup probe is reported;
the SDK does not automatically fall back to independent register reads.
P7 V2 uses its own status protocol. Lite requests Type2 feedback and accounts
for actual control replies per joint. H75 reads position, velocity and current
with `0x94`; a control acknowledgement without measurements is not a sample.
A write without a measured reply never refreshes feedback timestamps.

The managed A7/A7lite/P7 SocketCAN adapter now uses 100 us pacing; other
models/backends retain the existing interval. The virtual paced-query
case deliberately keeps 300 us for comparison with earlier software results;
its JSON records the actual value. Neither simulation nor the Lite hardware
results establish the rate of an untested arm/firmware/backend.

## Shared scheduler and receive path

All four models use the same periodic scheduler and managed CAN receive path.
Receive notifications now signal a separate event without waiting for the
query sweep's task lock. The event retains notifications arriving before the
worker sleeps. Each task refreshes its monotonic clock, retains its phase and
skips missed ticks. Configuration and stop still serialize with running tasks.

The RX worker takes an immutable callback snapshot without acquiring the TX
admission lock or creating a callback tuple per frame. Subscribe/unsubscribe
still serialize updates; as before, a callback already in a frame's snapshot
may finish after unsubscribe. Close still waits for the RX worker to stop.

H75 polling now retains actual managed send receipts, as A7/P7 do.
A query still waiting in the FIFO keeps its relay reservation; its response
timeout starts from physical send completion, avoiding duplicate unsent reads.
The default combined reply reports current in amperes. The independent IQ24
reads remain available by explicit request.
These changes do not introduce a new sensor API or add H75 support to ROS.
