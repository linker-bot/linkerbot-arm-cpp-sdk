# LinkerBot Arm C++ core

The C++17 target `linkerbot::arm` provides classic CAN codecs for A7, P7,
H75, H75 Pro and A7 Lite. Use the same `linkerbot::can` runtime as the hand. Each arm
has seven joints in increasing motor ID order: 61–67 on the left, 51–57 on
the right. The hand side is independent.


[Two arms and two hands](examples/dual_arm_hand/README.md) is a standalone
C++ build with two simulated channels and an optional read-only SocketCAN run.

## Build and test without CAN hardware

Arm SDK 2.1.0 requires Transport 2.1.x. Rebuild with matching headers and
libraries after upgrading from 2.0. To build with a matching local
`linkerbot-transport-cpp` checkout:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DLINKERBOT_TRANSPORT_CPP=/absolute/path/to/linkerbot-transport-cpp
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
```

A parent project can add the transport first, then call
`add_subdirectory(linkerbot-arm-cpp)` and link `linkerbot::arm`. Alternatively,
omit the source override to use an installed `linkerbot-transport` CMake package.
The tests use the in-memory transport and do not open a physical CAN bus.

## Shared arm and hand sessions

`<linkerbot/arm/device.hpp>` provides `ArmDevice` for A7, A7 Lite, P7, H75 and H75 Pro.
Give each arm and hand its own logical device on the shared channel. The arm
owns its receive route and uses the same `ArmCycle` scheduler as the transport
extension. The application drains `receive_until` and closes the device
session after destroying the arm. For example, after opening an arm session:

```cpp
#include <linkerbot/arm/device.hpp>

std::optional<linkerbot::arm::ArmSnapshot> sample(
    const std::shared_ptr<linkerbot::transport::DeviceSession> &session,
    linkerbot::arm::ArmModel model, linkerbot::arm::Side side,
    linkerbot::transport::Deadline deadline) {
    linkerbot::arm::ArmDevice arm(session, model, side);
    arm.start_polling(0.02);  // 50 Hz; choose a period supported by the bus
    while (linkerbot::transport::Clock::now() < deadline && arm.receive_until(deadline)) {
        if (const auto state = arm.state().snapshot())
            return state;
    }
    return std::nullopt;
}
```

`start_feedback_polling(joint_hz, current_hz, temperature_hz)` accepts rates
in Hz; the existing single-argument `start_polling` still accepts seconds.
`read_feedback(deadline)` waits for a fresh seven-axis snapshot. Use only
one reader per device; the SDK owns the reader when using its motor adapters.

`query` sends one motion scan instead of starting a periodic plan. A7 and P7
proximal joints use three read-only V1 registers per scan, P7 wrists use
0xFA, H75 requires combined 0x94 firmware, and A7 Lite uses the report-OFF
command described below. Configure non-default H75 scales before receiving
motion data. Pass measured V1 ranges to `set_ranges` for packed feedback.
All axis indexes are zero based. A new snapshot requires all three motion
fields on all seven joints to advance; H75 reports current, not torque.

`query_status` additionally reads mode and drive state. Drain and verify the
responses as well as the send receipts. `request_enable(true, deadline)`
requires fresh disabled feedback, a supported mode and a position on each
axis. It does not write Flash, switch drive modes, release brakes or infer
permission to move from a send receipt. `set_positions` requires confirmed
enable, mode and position within the requested maximum age (default 0.5 s).
Refresh status explicitly when using longer running plans. Supply seven
limits in radians and, for each A7 Lite joint confirmed in MIT mode, a
`MitTargets` entry containing velocity, kp, kd and feedforward torque.
For P7, `set_wrist` sets the P-T-M gains and feedforward torque.
Pure C++ `ArmDevice` polling only queries the wrists. It never repeats a
motion command implicitly; applications requiring ongoing P-T-M control
must keep sending explicit targets. The Python SDK retains its existing
P7 watchdog policy on the shared C++ scheduler.

`FeedbackPlan::from_rates` combines the requested measurements and selects
the registers and intervals for each drive. Only install its packed
`requests` on configured drives: V1 opcode 0x08 **writes** a current
reference and requires verified PP mode and a packed-feedback range probe.
For A7 Lite, `FeedbackPlan::configure_report_off` explicitly sends report-OFF
twice and checks for a quiet interval and a fresh response from every motor.
The read-only `ArmDevice` query path does not run these procedures.

`request_enable(false, deadline)` blocks new targets and cancels queued,
unclaimed motion. A writer that has already claimed a batch can still
finish it. Check the disable receipt and fresh feedback before closing.
`stop_polling` or destruction only releases scheduled work and routes;
neither sends a disable command. When another dispatcher owns the route,
use `ArmState` alone to encode batches and consume feedback.

### Explicit drive transitions

Stop polling, finish outstanding reads and check pending sends before
calling these synchronous `ArmDevice` methods. They take exclusive use of
the arm inbox, reject a concurrent reader and require matching replies
after the writer claims a request. The deadline covers the whole call,
including settling time and any rollback. Construction never initiates a
drive transition.

* `configure_modes(modes, deadline)` checks for disabled drives before a
  mode write and verifies each change. H75 uses a common PP or CSP mode;
  A7 Lite can mix PP, CSP and MIT. A7 and P7 accept PP only.
* `maintain(axis, operation, deadline)` explicitly resets faults, saves
  parameters or calibrates and saves zero on the four non-Pro models.
  Select `protocol::Maintenance::ResetFault`, `SaveParameters` or
  `CalibrateZero`. Stop the drive before calibration or a Lite reset.
* `configure_p7_flash(axis, group, deadline)` writes wrist Flash when needed.
  Select wrist index 5 or 6 and `P7Flash::PTM` or
  `P7Flash::CurrentLoop` explicitly. Matching words are left untouched.
  Changes require a disabled drive; allow time for a one-second save and
  readback. An interruption may leave partial changes: inspect the drive
  before retrying.
* `enable_checked(deadline)` verifies modes and status, then requests
  and confirms power on inactive drives. On failure it attempts to disable
  only those drives it tried to enable. No mode change, Flash write or
  brake release is implied.
* H75 also requires `release_h75_brakes(deadline)` before motion. It
  holds J1 and J2 at measured positions, checks drive enable and sends
  brake commands. The drive status does not prove physical brake state.
  A disabled or invalid status revokes that joint's permission at the
  writer, even if an enabled status follows before the application reads it.
  Explicitly release the affected brake again after verifying drive state.
* `disable_checked(deadline)` blocks motion and interrupts maintenance waits.
  It sends every permitted stop before collecting status replies. H75 brake
  locks go first; a failed lock prevents power-off for that joint. Timeout
  diagnostics distinguish a confirmed stop (`off`), a dispatched request
  without confirmation (`sent-unconfirmed`) and uncertain transmission
  (`tx-unconfirmed`). A claimed driver write can still finish after timeout.
  An unconfirmed stop or rollback blocks enables until a checked disable succeeds.

For A7/P7, `enable_checked()` rolls back only axes it tried to activate.
The C++ `maintain()` call checks the selected joint before writing zero.
The Python whole-arm `calibrate_zero()` checks all seven joints before the
first write; it never performs a partial calibration on an enabled arm.

## Motor protocols

`<linkerbot/arm/motor_protocol.hpp>` exposes frame builders and decoders in
`linkerbot::arm::protocol`. Builders return `can::Message` values without
opening an adapter or sending anything. Use the existing device session for
transmission and route frames to the matching motor before decoding.

`ArmState::routes()` supplies the matching route rules, including wrist
Flash replies. `identify(side, check)` accepts a read-only probe callback
and returns verified motor IDs alongside any incomplete or conflicting
evidence. Never select a model on proximal A7/P7 replies alone. The Python
adapter uses the same layout, discovery rules and drive mode values.

| Drive | CAN address | Commands and feedback |
| --- | --- | --- |
| A7; P7 joints 1–5 | Standard motor ID | V1 opcode plus little-endian float32. Decode packed 0x08/0x0A feedback with that joint's measured register ranges. |
| P7 joints 6–7 | Standard motor ID; Flash at 0x600 + ID | P-T-M control with 16/12-bit fields, status, fault and temperature. Flash replies match both motor and index. |
| H75 | Standard motor ID | Signed big-endian IQ24 registers. Combined 0x94 reports position in Q16 and velocity/current in Q14. Supply each joint's ratio, RPM, current and profile scales to `H75Scale`; current is in amperes. |
| A7 Lite | Extended; motor, master 0xFD and communication type | Type17/18 register I/O, MIT torque in ID bits 23..8 and four big-endian 16-bit fields, Type2/24 feedback. |

For example, these are read-only discovery frames:

```cpp
#include <linkerbot/arm/motor_protocol.hpp>

namespace wire = linkerbot::arm::protocol;
const auto proximal = wire::probe(wire::Drive::A7V1, 61); // A7 or P7 joint 1
const auto wrist = wire::probe(wire::Drive::P7V2, 66);   // P7 joint 6, Flash read
const auto serial = wire::probe(wire::Drive::H75, 61);
const auto lite = wire::probe(wire::Drive::A7Lite, 61); // Type17 loc_ref
```

Match replies with `matches_probe(drive, motor_id, frame)`. A proximal V1
reply alone cannot distinguish A7 from P7. The P7 wrist uses different
quantization from A7 Lite MIT, including rounding instead of truncation.

The Python SDK uses these codecs through the transport extension's
`arm_protocol` module. Its existing dispatcher and ArmCycle retain ownership
of the receive routes, deadlines, enabled-state checks and scheduled sends.
No additional CAN session is needed for the codecs.

## A7 Lite device and state

`A7Lite` takes a logical transport device and owns the seven extended receive
routes. Give the hand a separate device on the same channel. The caller owns
the device lifetime, pacing and deadlines. No polling thread is started.

```cpp
#include <linkerbot/arm/a7_lite.hpp>

std::optional<linkerbot::arm::A7LiteSnapshot> read_once(
    std::shared_ptr<linkerbot::transport::DeviceSession> device,
    linkerbot::arm::Side side, linkerbot::transport::Deadline deadline) {
    linkerbot::arm::A7Lite arm(device, side);
    const auto receipt = arm.query(deadline);
    const auto result = receipt.wait_until(deadline);
    if (result.outcome != linkerbot::transport::SendOutcome::dispatched)
        return std::nullopt;
    while (linkerbot::transport::Clock::now() < deadline && arm.receive_until(deadline)) {
        if (auto snapshot = arm.state().snapshot())
            return snapshot;
    }
    return std::nullopt;
}
```

`query` sends one Type24 **report OFF** per motor. Compatible firmware stops
unsolicited reporting and replies with Type2. This is a volatile reporting
change, not a register read. A dispatch receipt confirms transmission only.
Type2 has no transaction ID. Inspect the timestamps, drive states and faults;
a complete snapshot by itself does not prove that a command was acknowledged.
A wait timeout does not cancel in-flight transmissions.

If an adapter already owns the receive route, use **only** `A7LiteState` and
pass each classic feedback frame to `consume` with its monotonic reception
time. Type2 and Type24 refresh measurements; only Type2 addressed to 0xFD
advances the Type2 counter. A Type24 for another master cannot change the
drive state or clear a fault. The scheduler, status probes and cache all
ignore Type2 version replies starting with `00 C4 56`.
`latest(id)` reads one joint. `snapshot(after)`
returns a new revision only after all seven joints have individually advanced.
Its timestamp is the oldest included measurement. Start a new state on reconnect.

Type1 MIT targets and Type2/24 measurements use the physical joint's range:
J1/J2 RS03, J3 RS02, J4 RS06, J5–J7 RS00. The codec ranges in
`protocol::lite::axis_limits` do not replace mechanical limits. The single
motor helpers `protocol::mit` and `A7LiteState::decode` infer joints only
from the standard IDs (right 51–57, left 61–67, decimal). For shifted
IDs, use `A7LiteState(side, id_offset)` or supply a zero-based joint index
to `protocol::lite::encode_mit(id, axis, fields)` and
`A7LiteState::decode_axis(frame, received_at_s, axis)`. For example, with
left offset 4, ID 65 is J1 (axis 0), not the standard J5.

`encode_positions(angles, limits)` requires seven angles and seven matching
joint bounds in radians. It validates the whole input and returns raw Type18
`loc_ref` frames. It never submits a motion command. The controller retains
responsibility for enabled state, PP/CSP mode, feedback age, faults, stop
handling and target admission. No mode, enable or limit changes are performed.

## Offline kinematics and trajectory planning

The C++ planners in `linkerbot::arm::planning` do not require a CAN session.
Include `<linkerbot/arm/trajectory.hpp>` for joint-space plans. Speeds are in
rad/s, acceleration and braking in rad/s² and the sampling period in seconds.

```cpp
using namespace linkerbot::arm::planning;
Joints start(7, 0.0), goal(7, 0.05);
Profiles limits{Joints(7, 0.2), Joints(7, 0.5), Joints(7, 0.35)};
auto plan = JointTrajectory::synchronized(start, goal, limits, 0.01);
for (size_t i = 0; i < plan.size(); ++i) {
    const auto point = plan.point(i); // Sample only; no command is sent.
}
```

Use `synchronized` for the common CSP progress of A7 Lite and H75, or
`independent` for the P7 profile that stretches each axis to finish together.
`peaks` and `required_scale` check a sampled path against per-axis bounds,
including reversals, initial acceleration and final braking.

For long moves, keep the joint trajectory and sample `point(i)` on demand.
It is random-access and has no playback cursor. Validate the full motion before
admission, then reuse the same plan across bounded windows. Do not reset joint
velocity or the last dispatch timestamp at a window boundary.

When CMake finds Eigen3 3.3 or newer, `LINKERBOT_ARM_HAS_KINEMATICS` exposes
`<linkerbot/arm/kinematics.hpp>`. Build an immutable `Kinematics` from the
zero-configuration WORLD spatial Jacobian columns and TCP transform of a
serial revolute chain. Applications using Pinocchio can include
`<linkerbot/arm/kinematics_pinocchio.hpp>` and call
`from_pinocchio(model, tcp_frame_id)` after applying their world and tool
transforms. Link Pinocchio in that application only.

`forward` returns a transform in metres with a row-major rotation matrix.
`jacobian` returns TCP columns in LOCAL_WORLD_ALIGNED coordinates.
`inverse` runs bounded damped least squares. For difficult poses it retries
from the original seed using a projected dogleg and bounded quasi-Newton
steps. It returns no result if the requested tolerance cannot be met.
`CartesianLine::next` samples XYZ translation and shortest-arc rotation;
angles are RX, RY, RZ with rotation Rx × Ry × Rz. `next_joints` seeds each
solve with the previous solution and leaves the seed intact on failure.
Even a stationary line requires a finite, in-bounds seed of the right size.
`sample_joints` works on a private cursor, returns an empty path on
cancellation and throws if a solve fails. No partial path is published.
The optional fallback must return in-bounds joints that reach the pose
within tolerance. Validate the entire plan before submitting any motion.

Use `plan_cartesian` with the chain, its joint bounds and a speed profile
to retime and solve the complete line in one call. Cancellation discards
the result. A joint ramp stays lazy; a Cartesian line is capped at 100,000
samples. `ArmPath::preflight` checks motor order and representability before
the cycle can sample a path. Pass a `shared_ptr<const planning::LinearPlan>`
to play a completed plan without copying its rows. Keep it immutable during
playback and drain cycle events.

The Python SDK uses Pinocchio to load URDFs and calibrate the chain.
Standard seven-axis arms run FK, IK and Cartesian sampling in C++.
Python retains SciPy as a last resort for poses not solved natively and
supports custom models. Without Eigen, the C++ joint
trajectory API remains available.

## H75 Pro

Discovery reports `h75` for either H75 variant. Both use the same serial
probe and standard-frame IDs (left 61–67, right 51–57, decimal). To use
Pro, select `ArmModel::H75Pro` explicitly (configuration key `h75_pro`).

`read_feedback()` and `read_diagnostics()` report motor-side telemetry.
`read_h75_pro_positions(deadline, false)` reads the exact IQ24 position.
The seven signed ratios default to +100. Both sides use the drive zero directly:
all seven software offsets, including J2, default to zero. If a previous setup
relied on a unit-specific correction, supply its measured offsets explicitly.
To override them, edit a copy of `h75_pro_calibration()` and pass it to
`set_h75_pro_calibration()`. This changes the current connection only.
Load the verified URDF for the selected side for the Cartesian chain and bounds.

`h75_pro_snapshot()` reads the last complete sample without sending frames;
`wait_h75_pro_snapshot()` waits for a newer revision. With periodic feedback on,
the device drains replies in the background. A new calibration reprojects the
cached sample without changing its receive time. Speed uses the H75 6000 RPM
full scale. Profile compensation applies only to commanded velocity.
For a single sensor group, use `read_h75_pro_currents()`,
`read_h75_pro_temperatures()` or `read_h75_pro_velocities()`. These read the
corresponding polling cache when fresh, requesting only missing or stale axes.
Temperature reads do not run a full diagnostic sweep.

Use `enable_checked()`, `disable_checked()`, `lock_h75_pro_brakes()`,
`release_h75_brakes()`, and `stop_h75_pro_motion()` for explicit operations.
Pro uses all seven brakes. `enable_checked()` and `enable_pro()` still select
CSP, even after `configure_modes()` selected PP while disabled. To use the
drive's PP profile, explicitly call `enable_pro_mode(ControlMode::PP, deadline)`.
Both enable paths verify the selected mode and hold measured position before
releasing the brakes. Current mode is not a position enable mode.

Use `write_pro_profile(H75Profile::Velocity, rates, deadline)` with seven
joint speeds in rad/s while all drives are in PP. It checks the entire group
before transmission, uses H75 IQ24 scaling and the absolute calibrated gear
ratio, and enforces the URDF limits (1.83 rad/s on J3/J4, 3.14 elsewhere)
and the motor limit (2.0 rad/s at the default ratio). Zero speed is encodable.
`H75Profile::Acceleration` writes acceleration and deceleration together
on each axis; `H75Profile::Deceleration` writes only braking, both in rad/s².
Send completion does not confirm application by the drive. If transmission
fails, a subset of the settings may already be on the bus.

`reset_pro_error(deadline)` sends the existing H75 fault reset to all seven
drives and checks fresh alarm replies. It neither enables nor resumes motion.
Neither reset nor PP settings can interrupt an active trajectory. A stop
invalidates pending operations through the same optional motion epoch.

`calibrate_pro_zero(deadline)` explicitly writes the drive zero on **all seven
axes**. This is not a move to the existing zero, or a session-only correction.
Place the stopped arm at its mechanical zero and call `disable_checked()` first.
The current session must have sent the brake locks. The transaction checks
that the drives are disabled, resets and rechecks alarms, and requires raw
positions to change by at most 0.001 motor turns over 100 ms.

This site procedure uses the existing H75 single-byte HOME (`87`) followed by
single-byte SAVE (`0D`) once per drive. The vendor PDF and Weiyi V1.02 §7.3
instead describe a five-byte IQ24 HOME write. This implementation does not
probe either format by writing a fallback. It waits 300 ms after SAVE, checks
stability and fresh raw `06` positions within ±0.02 motor turns, and checks
the `94` motion sample with one extra IQ16 count for truncation. Success clears
session offsets and keeps the signed ratios. This tests live readback only,
not persistence after power cycling. If interrupted or unconfirmed, some
writes may already have reached the drives. Do not automatically retry;
inspect the per-axis positions before any further operation.

`move_h75_pro_j()` and
`move_h75_pro_l()` use the existing planner and native 40 Hz stream. Their
completion reports CAN dispatch; optional `0A` bytes are exposed separately.
MoveJ plans with 2% braking headroom to reduce long gaps when a 25 ms
tick runs late. This may add waypoints. Single-step moves and plans that
would exceed the deadline or waypoint budget retain the original curve.
If the next legal dispatch requires more than another half period (12.5 ms),
MoveJ can advance the seven axes together along their shared joint line.
The adjusted point must stay before the next planned point, keep each
step within one motor turn and pass the original speed, acceleration and
braking checks with the actual elapsed time. The final goal never changes.
If no such point exists, or an exact MoveL point misses that window, the
stream fails and requests all seven locks. This is not a host latency bound.
MoveL always starts from measured angles. During streaming the watchdog
spreads enable (2B), alarm (FF) and mode (55) requests over 21 slots every
100 ms. This includes 70 mode reads/s per arm, plus replies. A missing
register for three periods cancels the stream and requests a brake lock.
A received non-position mode reply also revokes unclaimed targets. MoveJ
and MoveL require the same PP or CSP mode throughout the trajectory. A
reported change invalidates pending holds and stream targets before writer
claim, even when diagnostics owns the reader or the drive switches back.
The same receive-side stamps gate trajectory completion. A change between two
queries that the drive never reports cannot be detected.
Already claimed writes can finish. Planning deadline expiry raises
`can::TimeoutError`; a stop requested by the caller raises `MotionStopped`.
Disable requires time for the 150 ms brake settling interval before power off.
After explicit manual release with all drives disabled, `stop_h75_pro_motion()`
preserves the release, while `emergency_stop_h75_pro()` sends all seven lock
commands and latches out new targets. With enabled drives, either stop
requires a complete enable mask, common position mode, no alarms and fresh
positions before a seven-axis hold. A failed check requests all seven locks
and reports the failure instead of sending an unverified hold. Lock delivery
does not establish the physical brake position. Once enabled in
position mode with released brakes, no alarms and fresh motion feedback,
`resume_h75_pro()` clears the software latch without replaying any command.
Use `h75_pro_software_stopped()` to inspect this latch. Independently,
`h75_pro_stop_pending()` reports an outstanding or unconfirmed stop.
If it remains true after a timeout, complete `disable_checked()` before
requesting motion. A later successful hold does not clear an earlier gap.
Supply joint rate profiles as speed, acceleration and deceleration rows (one
or seven values per row). MoveL also takes Cartesian rates and returns a
planning summary. To queue work asynchronously, capture `h75_pro_motion_epoch()`
before preparing inputs and pass it into the move so a later stop rejects
stale work, including after a resume.
`set_h75_pro_targets()` sends 1-based joint updates through the same cycle;
only a complete seven-axis batch may replace another unstarted full batch.
`h75_pro_target_health()` reports transport receipts, not physical arrival.
Targets use a single age budget from API entry. Only expired or missing
enable, mode and alarm registers of the addressed joints are refreshed
(500 ms validity). The planner applies the lower of drive and URDF speeds:
J3/J4 are limited to 1.83 rad/s, other joints to 3.14 rad/s. Reading
`h75_pro_target_replies()` drains queued echoes when idle without sending;
during an exchange it returns cached bytes. A requested stream interruption
raises `MotionStopped`, a subtype of `can::FaultedError`. An unconfirmed
brake write remains a fault; a subsequent stop retries the lock.
Call `shutdown_h75_pro()` before closing an owned control session. If shutdown
cannot confirm the lock send or disable feedback, retain the device and
session and retry shutdown. Closing a read-only session sends no drive commands.
Constructing or destroying the C++ object does not change drive state.
