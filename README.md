# LinkerBot Arm C++ core

The C++17 target `linkerbot::arm` supports A7 Lite on classic CAN with extended
identifiers. Use the same `linkerbot::can` runtime as the hand. The left arm
uses motor IDs 61–67 and the right arm uses 51–57. The hand side is independent.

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

## Device and state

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
