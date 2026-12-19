# Enable feedback and SDK software stop

A7, A7lite, P7 and H75 share these APIs:

```python
arm.enable()  # existing API; still returns None
status = arm.get_enable_state()  # current measured status for all seven drives
print(status.state)  # enabled / disabled / partial / unknown
for joint in status.joints:  # J1 through J7
    print(joint.motor_id, joint.enabled, joint.motion_ready, joint.motion_blocked_by)

cached = arm.get_enable_state(refresh=False)  # no CAN traffic
print(cached.is_fresh(0.5))
print(arm.is_software_stopped())  # cache-only, current SDK session
```

## Enable confirmation

The arm queries each drive after sending enable commands, with up to two
100 ms reply waits per drive. A7/P7 perform readback outside the shared target
lock so an absent reply does not block healthy drives' idle heartbeats.
Missing, invalid or explicitly disabled feedback produces
a WARNING containing side, joint and CAN ID, then processing continues with
the remaining drives. Feedback failures do not roll back healthy drives, latch
a software stop or change the return value. A return of None is not proof that
all drives enabled: inspect `get_enable_state()` for measured results.

H75 and A7lite also tolerate missing enable-state preflight replies and can
complete a partially enabled group without disabling its active joints.
Only confirmed-disabled drives may have their modes changed. An unconfirmed
drive must report the selected mode before its enable command is sent; a
missing reply leaves that axis's mode unknown and does not block confirmation
of the other axes. A conflicting or unsupported reply still raises an error.
`A7lite.control_modes` reports `None` for individual unknown modes.
An explicit mode switch reports a timeout if it cannot verify the mode;
the warning-and-continue policy applies to enable, not to mode selection.
H75 sends J1/J2 brake release only after the
respective drive confirms enabled. Another joint's missing feedback does not
prevent that send. If an already enabled axis still needs a release command,
a subsequent enable() reads and sends its measured position, then confirms
it is still enabled before releasing it. Missing position feedback leaves
that axis pending. A new enable request, a
disable or lock request, or an observed disabled reply invalidates the earlier
release send record. Brake delivery is not physical brake-position feedback.
A7 and P7 retain their existing reset/mode preparation, including P7's
V2 Rest transition; enable() is not a general read-only operation.

Failed actuator command delivery, connection loss, mode/configuration errors
and reported drive faults still raise. Existing H75/A7lite rollback handling
applies to those errors. Software stop interrupts an ongoing enable with
`StateError` without rolling back the already enabled drives.
The low-level H75Motor.enable() retains its strict readback contract; the
nonfatal group policy belongs to arm.enable().

## Measured status

`get_enable_state(refresh=True, timeout=1.0)` returns an immutable
`ArmEnableState`, with immutable `JointEnableState` objects for each axis.
`timeout` is a positive finite **per-joint reply budget**, not a total seven-axis
deadline; physical-send and query-ownership waits may add latency. Invalid
arguments raise ValidationError. Status failures are represented per joint,
allowing later drives to be queried. No enable, disable, target, mode, error
reset or stop-release writes are issued. Known closed, closing or faulted SDK
connections return unknown without issuing requests.

| Model/joints | Status evidence |
| --- | --- |
| A7; P7 J1–J5 | 0x2B enable register (0 or 1) |
| H75 | 0x2B enable register (0 or 1) |
| A7lite | Fresh Type2/Type24 status from existing active reports or SDK polling (0 stopped / 2 enabled) |
| P7 J6–J7 | FA state query with a fresh complete packed status frame (Rest / active) |

`enabled` is True, False or None (unknown). `received_at` is the host monotonic
reception time, never a Unix timestamp. Enable and disable writes invalidate
old samples and do not count as readbacks. A7lite refresh waits for existing
reports and never sends a report-off command; when no report arrives the
corresponding axis is unknown. A failed refresh returns unknown for that query
without erasing the last cached reply. An observed disabled or invalid status
continues to block position targets until the SDK has valid enable evidence.
Expired cached samples keep their original values and times;
check is_fresh() before using them. The aggregate state is unknown when any
reply is unknown/older than 0.5 s or the connection is unavailable. All fresh
True values mean enabled, all False mean disabled, and a known mixture is
partial. Sequential queries are not a synchronized seven-axis measurement.
An already returned result captures connection state at read time; obtain a
new result to observe a later close or bus error.

A7lite and P7 V2 replies also include fault_code. A7/H75 register replies do not
carry faults, so their fault_code is None; this does not certify absence of
faults. An enabled drive can still report a fault.

## Position readiness and selected joints

`motion_ready` combines fresh enable feedback and the SDK's checks for
position targets. `motion_blocked_by` is `None` when those checks pass,
or one of `enable_unconfirmed`, `disabled`, `faulted`, `mode_unknown`,
`position_mode_required`, `brake_release_pending`, `software_stopped`,
and `disconnected`. This is a snapshot: the SDK checks admission again when
you submit a target. Target admission does not query the bus for a newer reply
on every call. An enabled drive can still lack mode or brake confirmation.

```python
# J4 only, 0.15 radians. Other joint target caches stay unchanged.
arm.set_joint_angles({4: 0.15})
```

Joint numbers are one-based. The SDK checks the addressed joints for confirmed
enable, PP/CSP mode, faults and soft limits before queuing any target. For H75
J1/J2 it also checks that brake release was sent in the current enable cycle.
The method sends joint position targets without planning a trajectory. Use
the existing MIT APIs for A7lite MIT joints. `set_angles()` and
`move_j()` / `move_p()` / `move_l()` require all seven axes to be ready.

## SDK software stop

`is_software_stopped()` reports only this SDK instance's motion admission latch.
It performs no CAN I/O and does not claim to report a physical emergency-stop
switch, a drive-side fault or verified physical standstill. `emergency_stop()`
closes admission, cancels unstarted target and enable writes, and interrupts
the remaining enable waits. A send the transport has already started can
still finish. An unstarted hold expires at the stop's dispatch deadline.
It attempts a measured-position hold for each known or possibly enabled axis.
For an unknown mode, stale position or failed send it reports the affected
joint or CAN ID and keeps the stop latched. It does not send disable commands
because a reply or hold was unconfirmed.

`enable()`, status queries and `disable()` do not clear a latched stop.
`resume()` requires the worker to be idle, fresh complete feedback, every axis
ready in a known mode, and an accepted stop hold. It does not write a new
target or replay the old one.
