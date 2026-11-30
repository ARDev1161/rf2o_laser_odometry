# RF2O fork — M9.05b
Upstream pinned b38c68e46387b98845ecbfeb6660292f967a00d3. [Canonical plan](https://github.com/ARDev1161/libodom/blob/documentation/docs/execution_plan.md).
| Gate | State | Acceptance |
|---|---|---|
| R1 | PASS | Valid scan/frame/time admission, real baseline, processed stamps, failed solve suppressed, TF off default, Jazzy x86/ARM CI |
| R2 | PASS | Correct angular lattice at every pyramid, arbitrary scan geometry, pair-local solution without previous motion prior, synthetic translation/rotation and degeneration |
| R3 | PASS (synthetic calibration) | Final additive start-sensor delta uncertainty, calibration/replay, nonoverlapping pairs or justified joint noise |
| R4 | PASS (producer transport) | Typed interval and producer epoch/sequence, wrapper generation/epoch handshake; no TF/GT |
| R5 | TODO | Optional separate executable in odom_ros2, OFF/ON/missing dependency and replay, exact pinned fork |
| R6 | TODO | Physical acceptance M12 |
Legacy output diagnostic-only, unknown covariance. R1 preserves upstream smoothing; reject noncentered scans rather than incorrectly interpreting angles. No compatibility claim until R1–R5 accepted.

R2 draft is stacked on R1. Pair-local multilevel solve removes the temporal prior but does not imply independent adjacent scan pairs or validated final covariance. Tests use an analytic room with noncentered scan, lateral translation and yaw.

R1 exact CI 46334803166 2/2 merged ebc5245; R2 aff217f CI 46335017031 2/2 merged e89e176. R3 offline independent split calibration, final-delta covariance and held-out coverage; synthetic actual solver replay only. R4 must enforce nonoverlapping live pairs and explicit calibration/provenance before any admitted output. No hardware acceptance.

R3 951207b CI 46335586905 2/2, 480 actual RF2O pairs, 154/160 (96.25%) held-out coverage on each architecture, merged 1343ef8. R4 separate process, explicitly calibrated geometry and epoch handshake, nonoverlapping live scan pairs, pinned installed wrapper interfaces smoke. Actual graph fusion is R5. No production calibration.

R5 integration exposed evidence identity reuse after source reset: core ledger deliberately preserves stream watermarks. Preserve producer sequence across all wrapper generation/timeline changes; R4 standalone test now requires 3 after reset. Exact end-to-end R5 remains pending.
