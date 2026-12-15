# Feedback freshness

Use `get_snapshot()` and `wait_for_snapshot()` on A7, A7 Lite, P7 and H75.
These methods read the SDK cache without sending CAN frames. Per-field timing
remains internal to driver health and recovery.

By default `is_fresh` reads `time.monotonic()` when called. An explicit `now`
must use that same clock and should be read **after** obtaining the snapshot.
Obtain a new snapshot on each iteration to observe subsequent close/CAN faults;
an already returned object does not change. Failed connection cleanup still
invalidates new feedback reads immediately. Silent loss of feedback is detected
by age, without requiring the CAN backend to raise an error.

A7 and P7's first five motors receive position, velocity and torque independently.
Each field retains its own reception time. A7lite and P7's last two motors replace
all three fields atomically from one feedback frame. Across motors the snapshot
is not a simultaneous measurement. Target/configuration writes, repeat reads,
and delayed consumption by A7's polling scheduler do not refresh these times.
Even invalid numeric feedback replaces its field, so a nonfinite reply cannot
leave an earlier valid field masquerading as the latest observation.

CANTransport preserves the route's original host reception time through the SDK
queue. The legacy dispatcher captures time once before invoking any SDK
subscriber. Slow callbacks cannot refresh later motor decoders' timestamps.
Calling a motor decoder directly, outside either receive path, uses the current
host monotonic time as a compatibility fallback.

These are **host reception times**, not device sampling timestamps or adapter
hardware timestamps. CAN/driver queues and firmware latency before host reception
cannot be inferred from them. Protocols without transaction IDs may still deliver
an indistinguishable late same-register reply.
Choose the age threshold above the slowest configured feedback period and
expected scheduling delay; 0.5 seconds is the ROS2 default, not a hardware latency
guarantee. A7's default torque period is 50 ms; P7 V2's heartbeat period is 200 ms.

`get_angles()`, `get_velocities()`, `get_torques()` and `get_state()` retain their
existing signatures and cache semantics. They do not enforce freshness and may
return old values after close. Their historical Unix `timestamp` fields are
unchanged; do not mix them with the new monotonic times. `get_state()` also
computes forward kinematics and is unnecessary for frequent joint publication.

The [ROS2 adapter](https://github.com/linker-bot/linkerbot-arm-ros2-sdk)
uses complete snapshots for state publication and retains internal per-field health diagnostics. It suppresses incomplete/stale state and maps reception times
conservatively into the node's ROS clock. See its
[feedback documentation](https://github.com/linker-bot/linkerbot-arm-ros2-sdk/blob/main/docs/feedback.md)
for `JointState.header.stamp` semantics.

## Complete samples for streaming consumers

The Hand SDK-style cache reader is available on all four arms. Call it from
a consumer thread when waiting is appropriate:

```python
from linkerbot_arm import PollingPlan

arm.start_polling(PollingPlan(joint_state_hz=300.0))
previous = arm.get_snapshot()
while previous.connected:
    snapshot = arm.wait_for_snapshot(previous, timeout=0.1)
    if (snapshot.connection_generation, snapshot.snapshot_sequence) != (
        previous.connection_generation, previous.snapshot_sequence
    ) and snapshot.is_fresh(0.5):
        consume(snapshot.angles, snapshot.measured_speeds, snapshot.captured_at)
    previous = snapshot
```

Neither snapshot reader sends CAN traffic or computes kinematics. Before the first
complete sample, the snapshot's measurement vectors and `captured_at` are
`None`. Timeout returns the latest cached snapshot. A new revision requires
all measured fields on all seven axes to have advanced since the last sample;
valid measured replies to control commands may contribute. The API retains only
the latest complete sample. Closing the connection or a bus fault wakes waiters
with a disconnected revision; create a new arm instance to reconnect.

`ArmSnapshot` is immutable. Its angle, speed and torque tuples are in rad,
rad/s and N·m, respectively; H75 provides `currents` in A and leaves
`torques` as `None`. The single `captured_at` value is the oldest included
host monotonic reception time in seconds. It is not the wall clock or a
synchronized seven-axis sample time.
