# Changelog

## [Unreleased]

## [2.1.0] - 2026-12-28

- Build with Transport C++ 2.1.x (minimum 2.1.0) and rebuild downstream applications.
- Recheck H75 Pro drive status when another register expires during a direct target's preflight reads. Keep the original target deadline.

- Apply per-joint A7 Lite MIT ranges to shifted routes, including single-motor
  codecs with an explicit axis. Ignore version replies in scheduling and
  lifecycle checks, and preserve drive status on foreign Type24 reports.
- Use the drive zero directly on both H75 Pro arms, including J2. Supply any
  unit-specific motor offsets explicitly through the calibration API.
- Support explicit H75 Pro PP enable, seven-axis H75 speed and ramp profiles,
  and fault reset with alarm readback. Default enable still selects CSP.
- Add explicit H75 Pro drive-zero calibration using the site's single-byte
  HOME/SAVE sequence with no write retry and live position verification.
- Retime delayed H75 Pro MoveJ samples along the original joint line without relaxing dispatch limits. Stop if the braking window cannot be recovered.
- Check receive-side mode changes and the stop generation before writer claim and trajectory completion. Expose unresolved stops through `h75_pro_stop_pending()`.
- Give the shared arm/hand example independent admission domains and report per-axis receive gaps.
- Monitor H75 Pro mode alongside enable and alarm replies. Stop on transient PP/CSP changes and request brake locks when a seven-axis hold cannot be verified.
- Revoke unclaimed H75 Pro targets on a non-position mode reply. Report planning expiry as a timeout, separately from an explicit stop.
- Lock manually released H75 Pro brakes during an emergency stop if all drives are disabled; a normal stop preserves that manual release.
- Select H75 Pro explicitly. Reserve brake settling time before changing state, recover indeterminate brake writes, and bound direct target lifetime from API entry.
- Refresh only stale target status, consume queued echoes without issuing reads, distinguish requested stops from faults and enforce both drive and URDF speed limits.

## [2.0.0] - 2026-12-26

- Provide a C++17 ArmDevice for A7, A7 Lite, P7 and H75 with seven-axis motion, feedback, startup and shutdown checks.
- Share a CAN session with a compatible Hand SDK and keep safety feedback separate from requested targets.
- Build with Transport C++ 2.0.x. Eigen 3.3 or newer enables optional forward kinematics. See the README for source builds and offline tests.
