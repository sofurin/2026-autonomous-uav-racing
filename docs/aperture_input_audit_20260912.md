# Aperture input audit — 2026-09-12

This increment audits the recorded producer/consumer budget and adds explicit full-attitude frame transforms. It does not enable independent aperture flight, alter uncertainty admission, or deploy to NUC. The new physical frame methods are separate from legacy `at`/`optical_at`. Independent mode now uses source-time PX4 attitude for typed shadow, preview and view geometry, and derives selected guidance and normal from the same typed gate observation. Existing controller-aligned trial mode retains its prior coordinate convention.

## Recorded evidence

Input is `/home/lenovo/uav/analysis/flight-276e6f8-20260912/{telemetry,shadow_candidates}.json`. The previous 79-frame statement referred to the first-gate pre-crossing subset, not the complete recording. This audit includes all 151 complete candidate publications: 88 for gate 1, four for gate 2 and 59 for gate 3. Repeated publications are not treated as statistically independent measurements.

Every published positional-region flag reproduces from polygon inradius and recorded center error. All 92 rectangular candidates have an empty positional region. Nine of 59 circular candidates have a nonempty positional diagnostic, but none of the 151 retains a positive positional margin when the illustrative 0.16 m execution tracking requirement is applied, even crediting the already embedded 0.02 m tracking allowance. Angular errors are not included in that optimistic sensitivity count, so it cannot establish path admission.

The nominal full rectangular region is built from an assumed 1.20 by 0.70 m opening, 0.40 by 0.40 m projected body, 0.02 m tracking and 0.05 m safety per edge. Remaining half-height is 0.08 m. Merged partial/full regions can be substantially thinner (inradius minimum 0.00864 m). Even at zero distance and zero plane RMS, the full rectangle detector base plus translation bound is 0.10 m, already larger than the 0.08 m half-height. This profile therefore cannot produce a nonempty full-rectangle positional region; more detections alone cannot resolve that configuration conflict. These dimensions remain assumptions; outer measured dimensions must not be substituted for a measured inner opening.

For all 94 unmerged full candidates (35 rectangles, 59 circles), the recorded scalar center bound reproduces to below 6e-13 m as detector base + plane RMS + translation bound + range times rotation bound. The checked profile is `perception-gate-continuity/ros2_ws/src/racing_planning_ros/config/unified_passage_shadow_recorded_20260905.yaml`; numerical reconstruction verifies consistency with the effective values, not their empirical calibration.

Rectangle components: fixed 0.08 m detector base, 0.01319–0.04667 m plane RMS, fixed 0.02 m transform translation, 0.02950–0.06967 m range/rotation term. This is a configured uncertainty envelope, not measured vehicle drift. Normal bounds are known for unmerged full rectangles, but in-plane angular bounds remain unknown. Partial/full merging retains unknown partial angular bounds. All full circles have finite angular bounds; the earlier unknown-angle finding must not be generalized to circles.

## Budget ownership finding

Historical audit state at `b5afc88`: the subsequent implementation is documented in [aperture_budget_contract_20260912.md](aperture_budget_contract_20260912.md).

The producer's nominal polygon already incorporates tracking allowance. The independent consumer currently erodes it by the entire requested tracking allowance again, so the same tracking category gets 0.02 + 0.16 m in the audited scenario. A coherent contract should apply only `max(0, required_tracking - embedded_tracking)` in addition to the nominal polygon. The diagnostic tests validate that arithmetic; live code is not changed because `PlannerObservation` does not yet carry an independently validated embedded-budget contract. Guessing producer credit from polygon size or silently parsing an opaque model key would be unsound. Removing the 0.02 m overlap alone does not restore any recorded candidate.

The nominal polygon is not the already position-eroded polygon: `evaluate_position_budget` sets a diagnostic flag without modifying vertices. Therefore adding the recorded center error to that nominal polygon is not automatically a second application of the same full-source positional error. Merged partial regions have additional hypothesis/pose erosion and need separate provenance; a blanket subtraction there is unjustified.

## Full-attitude frame increment

Added `PlannerFrameAdapter::add_attitude`, `physical_optical_at` and `physical_at`. PX4 body-FRD attitude is interpolated at the source event, composed with the existing FLU/FRD body-axis conversion and camera extrinsics. The optical mapping includes the camera lever arm; the world mapping uses the same source-time VIO pose. Missing/wide brackets, invalid calibration/quaternions and time reversal refuse output. Callers must clear all histories on PX4 attitude or localization reset counters, in addition to time-order validation.

Across 151 source snapshots, the full-attitude/lever-arm calculation differs from legacy yaw-only mapping by 0.06738–0.13784 m (median 0.07946 m). Vertical differences range from -0.10012 to +0.06900 m. These are algorithm differences under the existing body-axis and co-located-IMU-origin assumptions, not surveyed gate-position errors or newly calibrated accuracy. First-gate differences reach 0.09737 m; the all-gate maximum belongs to a later gate.

Regression fixtures include all 151 source snapshots and independently calculated Python/SciPy results. Synthetic tests keep a gate fixed in the world while changing body pitch/roll, check the camera origin offset, interpolation, missing data and reset behavior. The old mapping remains unchanged for existing trial modes. Independent ROS execution is now wired to the full-attitude path. The node subscribes to `/fmu/out/vehicle_attitude` only for independent mode, clears frame histories on quaternion reset, and refuses geometry without an attitude bracket. Legacy guidance/shape/normal/centered/valid publications have no authority in this mode: the selected typed observation supplies geometric center, expected shape and normal with its original event time. The legacy guidance vector is already offset from camera center and cannot be blindly reinterpreted as a raw optical point. This does not add surveyed calibration or real-flight validation.

## Next implementation boundary

1. Carry explicit budget provenance from perception to the consumer; account for body, safety, measurement, transform and tracking exactly once, with source identity and reset semantics preserved.
2. Check the physically consistent input route against live ground observations and source calibration. The ROS wiring is complete; actual IMU/body origin alignment and uncertainty remain to be validated.
3. Validate actual inner opening and body envelope assumptions, and derive/check directional detection and angular uncertainty using depth support and recorded consistency. Covariance or repeated observations do not automatically establish a hard bound; do not simply set unknown values to zero.
4. Replay admission and route selection with these contracts before any ground startup or flight. Existing offline body-envelope and causal-center tools in the production perception worktree are useful references, with their conditional assumptions retained.

DSH was requested for an independent audit but returned `MISSING_CREDENTIAL` for `deepseek-official`. No DSH review is claimed. Production perception at f52df6f was read only; integration worktree perception was not deployed over it.

## Validation of the integrated input route

14 CTest suites / 380 individual C++ tests and four Python audit tests pass. The recorded 151-frame positional diagnostics reproduce exactly; 94 unmerged source error ledgers reproduce to floating-point roundoff. Full-attitude C++ transforms match independently generated recorded snapshots.

The localhost ROS fixture now uses a fixed world gate, synthetic 10-degree body pitch, matching VIO and PX4 attitude, and deliberately contradictory legacy guidance. Before the ROS frame/input fix, it remained at first-gate alignment and completed zero gates. After the fix it completes rectangle–rectangle–circle, preserving the off-center straight route. Missing or invalid PX4 attitude, wrong typed gate shape and an empty error region each complete zero gates. The existing controller-aligned two-gate fixture also passes. All outputs are remapped away from PX4 inputs and no automatic arming command is emitted. Per-run metrics are in `aperture_input_ros_20260912.json`.

These tests establish input consistency and rejection behavior in an ideal reference-follower setup, not real airframe dynamics or real-flight racing performance. Reacquisition after stopping, large turns, and additional partial-observation authority are not newly validated by this increment.
