# Whole candidate comparison and bounded remembered-aperture execution — 2026-09-13

## Recorded candidate comparison

All 501 recorded Sep 12 candidates were reconstructed and re-solved using the production MINCO backend. Maximum old-curve reproduction error was 3.27e-14 m. The audit first verifies source/world polygon agreement and restored-target containment, then reconstructs the initial velocity from the old curve; the zero-start-acceleration convention and 1 m/s distance-based timing profile must reproduce the originals.

348 partial-only rectangular candidates change when the discarded target is restored. Complete-only and merged candidates are retained as baselines here: the old merged record does not recover all original full-source geometry. The restored target updates the final normal stop offset and the corresponding piece durations, matching the online builder.

Median curve length changes from 3.31155 to 3.28757 m. Median integrated squared jerk changes from 307.4645 to 307.5712; only 40 of 348 curves reduce jerk. Paired median jerk change is +0.03734%, with extremes -0.76963% and +0.56496%. Restoring the intended target fixes information loss, but is not a demonstrated smoothness or race-speed improvement.

Every one of these 348 old/new candidates has its largest acceleration in the final stopping piece. Median peak is about 5.666 m/s² in both variants. This is an uncertified shadow spline, not measured aircraft acceleration or an admitted flight command. Timing and the stop/continuation policy are therefore more relevant next targets than moving the crossing point alone.

489 same-target publication pairs were compared at the next observation time. Old/new median position forecast gaps are 0.570/0.562 mm and velocity gaps 0.01433/0.01429 m/s. These are prediction-versus-next-source-state differences; the shadow curves were not necessarily executed. They are not flight handoff discontinuities.

There are NO multi-gate candidate publications in this recording. An isolated actual ROS unified-node test separately verifies three-gate internal-knot position, velocity and acceleration continuity to 1e-7. Synthetic gate speeds are approximately 1.565, 0.372 and 1.889 m/s. No internal knot stops, but the second-gate speed dip shows that mathematical continuity alone does not provide uniform racing speed. This test uses synthetic full detections/VIO/timing and a recorded partial fixture, not a real flight replay.

Reproduction: build the existing offline_minco_resolve CMake target, then run tools/compare_partial_candidate_paths.py with the decoded shadow JSON, backend binary, and --output. The adjacent JSON contains input hash and summary. Full per-candidate results remain /home/lenovo/uav/analysis/flight-276e6f8-20260912/partial_candidate_comparison.json.

## Execution connection

The control worktree now has an opt-in remembered-aperture adapter and ROS ingress integration. It maps the original complete source at its own physical frame/time, adds explicitly supplied temporal position/angular errors, and treats the current partial polygon solely as an additional point-selection restriction. Physical opening, body, tracking and angular-clearance checks remain independent of the partial fit. The existing executor regenerates and checks the trajectory in the joint region.

The converted native observation retains the ORIGINAL complete source timestamp and complete-source geometry. It is not a current full-image detection; repeated partial messages cannot renew full confirmation or freshness. Current-partial and original-full timestamps remain separate in the preparation result. Error coverage must include the whole trajectory through the latest permitted adoption time.

See the control worktree's docs/flight-baselines/remembered-aperture-execution-2026-09-13.md for configuration, ROS positive/negative results and remaining calibration requirements. No deployment or hardware startup occurred.
