# Changelog

## [2.0.0] - 2026-12-26

- Provide a C++17 ArmDevice for A7, A7 Lite, P7 and H75 with seven-axis motion, feedback, startup and shutdown checks.
- Share a CAN session with a compatible Hand SDK and keep safety feedback separate from requested targets.
- Build with Transport C++ 2.0.x. Eigen 3.3 or newer enables optional forward kinematics. See the README for source builds and offline tests.
