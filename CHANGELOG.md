# Changelog

## [Unreleased]

## [1.1.0] - 2026-12-19

### Added

- Discover complete robot arms on active SocketCAN interfaces with `discover_arms()`; discovery leaves inactive interfaces untouched.
- Read each drive's confirmed enable and motion readiness with `get_enable_state()`. Use `set_joint_angles()` to command selected joints that are ready to move.
- Read firmware versions on supported motor modules and motor serial numbers on H75.

### Changed

- Schedule joint targets and feedback per axis, reusing valid control replies when the protocol supplies them.
- Keep only the latest pending streaming target. A group that has started sending finishes without mixing axes from a newer target.
- Validate the drive state, configured mode, and fault status before admitting position targets. After a software stop, call `resume()` explicitly.

### Fixed

- Avoid implicit disable during H75 and A7 Lite control and lifecycle operations; report unconfirmed enable or rollback to the caller.
- Correctly distinguish H75 brake sends and A7 Lite status replies when events share the same host clock timestamp.
- Retry A7 and P7 packed-feedback range reads during startup before failing on missing calibration.
- Extend the zero-side J2 limit to +8° on the left H75 and −8° on the right H75.
- Apply the H75 joint speed cap to CSP linear planning while retaining the existing PP encoding and compensation.

### Documentation

- Describe P7 as a position-controlled arm. Distinguish drive-reported joint torque from internal wrist torque feedforward.

## [1.0.1] - 2026-12-15

### Added

- Use `PollingPlan` to configure joint state and temperature polling; read complete seven-joint samples with `get_snapshot()` and `wait_for_snapshot()`.
- Expose `set_angles()` on all four models for direct joint targets. A7 Lite supports planned point and linear motions in CSP when every joint uses CSP.

### Changed

- Use adaptive feedback for A7 and P7, active polling for A7 Lite, and combined position, velocity and current feedback for H75. H75 current is in amperes; torque remains unavailable.
- Require an explicit plan in `start_polling(PollingPlan(...))`; replace public `get_feedback()` with snapshots. Use `set_angles()` for direct targets and `move_j()`, `move_p()` or `move_l()` for planned moves.
- Require `linkerbot-transport[can]>=1.0.1,<2.0.0` for selective cancellation of queued motion sends.

### Fixed

- Latch software stop, discard queued motion, and require explicit `resume()`. Recovery does not replay old targets or home the arm.
- Fix polling scheduling and receive timestamps; align the bundled H75 URDFs with the calibrated XC kinematics.

## [1.0.0] - 2026-12-13

- Align source package metadata to the 1.0.0 baseline and require Transport
  >=1.0.0,<2.0.0 with the existing CAN extra. This was a source baseline.

- Recheck P7 point-waypoint velocity and acceleration against actual admission
  intervals; defer the same synchronized waypoint after scheduling stalls instead
  of exceeding the original profile. Keep nominal timing and MoveL paths unchanged.
- Defer repeated interrupts during cancelled-worker cleanup for A7/A7lite/P7/H75;
  preserve the first exception and keep CAN open until restoration finishes.

- Keep A7/A7lite/P7 point-pose planning inside motion ownership; stops and
  disable cancel target admission after IK. Wait for worker cleanup and profile
  restoration before closing CAN; reject new motion during close and self-close.
- Latch A7lite software stops until explicit enable or successful PP home.
  PP/CSP hold zero speed limits and replace pending targets; MIT holds use at
  least Kp=20 and Kd=1. Failed/cancelled recovery keeps the latch. Profile cleanup
  cannot resume motion; physical hold behavior still requires hardware validation.
- Use synchronized triangular/trapezoidal joint profiles for P7 move_j/move_p.
  Limit external target velocity/acceleration using monotonic time, first-cycle
  feedback hold and actual elapsed time. Periodic input is required;
  blocking=False still sends the full host trajectory synchronously. MoveL
  continues to constrain the TCP path, not every joint near singularities.
- Validate soft limits atomically and return copies; reject invalid/non-finite
  linear planning inputs before generating waypoints. Serialize A7 relay creation,
  filter malformed/non-finite replies and include lock wait in read timeouts.

- Fix six H75 review findings: reserve IK requests through cancellation; await
  lifecycle send completion and read back enable state before brake release;
  skip disabling joints whose brake-lock command fails; exempt emergency holds
  from ordinary target-age expiry; wait for motion restoration before closing;
  serialize profile admission/caches and reject external tuning during SDK motion.
- Keep fatal CAN callbacks from blocking checked-send waiters. Lifecycle timeouts
  expire unstarted queued frames; send/readback results do not certify physical
  brake motion or EEPROM persistence.

- Add H75 from linkerbot-python-sdk feat/h75_arm@9041b05: IQ24 joint drivers,
  configurable per-joint scaling, left/right URDF and lazy public exports.
  Use explicit amperes via get_currents()/get_current_states(); torque remains
  unavailable rather than mislabeling current as Nm.
- Integrate H75 with both CAN backends, indexed replies, one periodic worker,
  atomic target admission and failed-initialization cleanup. Unknown profile
  velocity/deceleration require configuration; caches track accepted encoded values.
- Preserve H75 PP/CSP mapping and proximal brake ordering, add best-effort disable
  after failed enable, and require disabled/idle mode changes and calibration.
  Point moves require PP; linear streaming supports cancellation and independent
  acceleration/deceleration restoration, including H75's lower acceleration floor.
- Add H75 reference pages and explicit smoke/calibration tools. Firmware scaling,
  physical brake timing and migrated hardware behavior still require verification;
  ROS2 model registration and deployment changes are outside this migration.

- Port the P7 PTM control fix from linkerbot-python-sdk 6f6da6b: use 16/12-bit
  packed position, velocity, Kp, Kd and torque frames on joints 6/7, with default
  Kp=4, Kd=15 and zero feedforward. V2 velocity-loop gain setters are now no-ops;
  profile velocity remains a host planning value rather than PTM feedforward.
- Ensure V2 Flash Control Mode 0x02 before feedback initialization and heartbeats.
  Skip writes when already PTM; otherwise enter Rest, write/save and verify the
  mode. Failures propagate through existing connection cleanup. Reverting Python
  code alone does not restore the old motor mode; see docs/MIGRATION.md.
- Keep atomic target admission, heartbeat ordering, indexed Flash replies,
  periodic scheduling and cancellation. Replace the private Servo encoder with
  the PTM encoder; public arm call signatures remain compatible.
- Add the five-page Chinese P7 reference based on upstream f616481, adapted to
  linkerbot_arm and its actual motion, state, coordinate and persistence behavior.

- Read A7 profile velocity from 0x1C separately from measured velocity (0x05),
  including P7's first five joints. Validate nonzero-motion timing parameters
  before admitting targets; zero/unknown/non-finite profiles now raise StateError.
  Rejected A7/A7lite profile writes no longer update accepted-value caches.
- Finish and validate all three models' linear plans before temporary parameter
  changes or execution. Share ordered streaming with P7 move_j: wait at least
  10 ms between submissions, stretch time on delays, and never catch up in bursts.
  Keep motion busy through streaming and cleanup, and stop new targets on cancel.
- Attempt both parameter restores on failure, preserve the original exception,
  and serialize cleanup with stop/disable so it cannot interrupt A7lite's zero-speed
  hold. Motion return values still do not prove physical arrival.
- Match A7lite register replies and P7 V2 Flash replies by address/index; reject
  malformed frames before completing a read. Same-address reads remain serialized;
  the wire protocol cannot distinguish a late reply to the same address.
- Share bounded read-only startup probing across all three models: 100 ms first
  attempt, 200 ms retry for missing joints only, 2.5 s total discovery budget.
  Keep public motor timeout defaults and include joint IDs/attempts in failures.
- Clean up failed arm initialization on both CAN backends. Keep failed physical
  shutdown retryable; `close()` now reports cleanup failures instead of silently
  succeeding. Successful calls still return None and repeated close is safe.
- Preserve application exceptions if context-manager cleanup also fails.
- Add `home_cancellable(cancel_event)` for lifecycle integrations on all models.
  Stops/disable cancel motion waiting; P7 ceases new home waypoints after
  cancellation. Existing home/move_j signatures and accepted FIFO order remain
  unchanged. The caller must still issue emergency_stop or disable to stop motors.

- Identify the arm side, one-based joint number and CAN ID in startup discovery
  and missing-feedback errors for A7, A7lite and P7.
- Default A7, A7lite and P7 to CANTransport. Keep explicit
  `LINKERBOT_ARM_TRANSPORT=dispatcher` selection and existing constructors,
  control calls and direct `CANMessageDispatcher` imports. Unsetting the variable
  now restores CANTransport for newly constructed arms.
- Use one periodic worker for A7 queries and P7 queries/heartbeats, preserving
  configured intervals and A7lite unsolicited reporting. Register read waiters
  before sending so synchronous or fast responses cannot be lost.
- Atomically admit complete arm target groups and preserve target caches on
  rejection. Add opt-in target age admission/expiration and zero-I/O motion
  queue health; P7 heartbeats never revive expired or failed targets.
- Both arm CAN backends use transport FIFO batches and require the source commit
  in `requirements/transport.txt`. Public calls, FIFO ordering, 2000-frame
  capacity and successful-send pacing remain compatible; no release is implied.

- Add A7 Lite extended-frame MIT and CSP modes, per-joint mode selection,
  mixed-mode target streaming and CSP speed limits from the full SDK's #177.
- Stop each joint using its configured mode: PP/CSP keep their respective speed
  limits at zero until explicit recovery; MIT commands a hold at the measured position. Mode changes
  stop every motor before writing the new mode; call `enable()` afterwards.
- Validate complete angle batches before sending, including non-finite and float32-overflow targets with soft-limit checks disabled.
- Preserve existing PP signatures, `ControlMode.PP` value, ROS2 `_set_angles`
  integration, lazy kinematics loading and transport 1.0.0 compatibility.

## 0.6.0 — Unreleased

- Import the SDK through `linkerbot_arm`. This distribution does not provide the old
  `linkerbot.*` paths; see the [migration guide](docs/MIGRATION.md).
- Require `linkerbot-transport[can]==1.0.0` for CAN communication.
- Share CAN FD I/O and vendor-library ownership with transport, retaining arm's
  existing imports, message models, `Future[None]` receipts and close behavior.
- Keep arm dispatcher calls compatible: `send()` returns `None`, queue overflow raises
  `queue.Full`, and sending after a bus fault raises the arm `CANError`.
- Re-export `CanInterface` from transport. Arm exception names and positional arguments
  remain available and also match the corresponding transport exception categories.

## 0.5.4 — Independent arm distribution

- Provide A7, A7lite, P7, kinematics and six URDF resources as a standalone arm SDK,
  retaining the original `linkerbot` imports in this version.
- Retain shared CAN/CAN FD, exceptions, relay, queue and motion timer interfaces.
- Remove hand modules and their TOML persistence dependencies.
- Support NumPy 1.x / SciPy versions used by ROS2 and a `kinetix` extra for standalone installations.
