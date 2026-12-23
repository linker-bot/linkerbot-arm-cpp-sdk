# Two arms and two hands without Python

Build with matching checkouts of linkerbot-transport-cpp, linkerbot-hand-cpp and
linkerbot-arm-cpp as sibling directories. From the Arm C++ repository:

```sh
cmake -S examples/dual_arm_hand -B build/dual -DCMAKE_BUILD_TYPE=Release
cmake --build build/dual --config Release
ctest --test-dir build/dual -C Release --output-on-failure
```

The two dependency paths can also be supplied with
`-DLINKERBOT_TRANSPORT_CPP=/path/to/transport` and
`-DLINKERBOT_HAND_CPP=/path/to/hand`. Each arm and hand has its own session;
the runtime opens a single adapter per channel. The arm consumes its primary
route; only the hand worker reads the hand route. A dispatch receipt is not
device feedback. Motion polling alone does not renew the drive-mode register:
the simulated controller refreshes it separately and checks drive transitions.

With no arguments both channels are **simulated**. The test checks enable,
seven-axis batches, L6 command feedback, complete 5 × 12 × 6 tactile samples,
disable and independent session shutdown. Simulation limits and targets
apply only to the fake devices.

On Linux, `build/dual/dual_arm_hand --socketcan` runs a **query-only** example
on already configured 1 Mbit/s Classic CAN interfaces. It assumes a stopped
right A7 Lite (51–57) on can0, a stopped left A7 Lite (61–67) on can1, and a
left L6 (0x28) on each. It sends Type24 report-off queries and L6 position
and tactile reads. Use only on an idle, verified rig; no device discovery,
mode switching, enable or position writes are performed in this mode. The
325/100/40 Hz rates are for this pairing, not defaults for other devices.
