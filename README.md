# LinkerBot Arm C++ core

The C++17 target `linkerbot::arm` provides classic CAN codecs for A7, P7,
H75 and A7 Lite. Use the same `linkerbot::can` runtime as the hand. Each arm
has seven joints in increasing motor ID order: 61–67 on the left, 51–57 on
the right. The hand side is independent.

## Build and test without CAN hardware

With a matching local `linkerbot-transport-cpp` checkout:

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

## Motor protocols

`<linkerbot/arm/motor_protocol.hpp>` exposes frame builders and decoders in
`linkerbot::arm::protocol`. Builders return `can::Message` values without
opening an adapter or sending anything. Use the existing device session for
transmission and route frames to the matching motor before decoding.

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
advances the Type2 counter. `latest(id)` reads one joint. `snapshot(after)`
returns a new revision only after all seven joints have individually advanced.
Its timestamp is the oldest included measurement. Start a new state on reconnect.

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
`inverse` runs bounded damped least squares, returning no result on failure.
`CartesianLine::next` samples XYZ translation and shortest-arc rotation;
angles are RX, RY, RZ with rotation Rx × Ry × Rz. Seed each inverse solve
with the previous solution. Reject failed solves before submitting a plan.

The Python SDK keeps Pinocchio for URDF loading and custom models, plus
SciPy dogbox/SLSQP for difficult IK targets. The extension reuses the
calibrated Pinocchio model for built-in seven-axis arms. Without Eigen,
joint trajectories remain available and Python handles FK, IK and MoveL
interpolation. Python retains cancellation and the bounded MoveL retry policy.
