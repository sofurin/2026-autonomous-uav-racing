# Preserve the partial detector's crossing target — 2026-09-13

The partial passage producer already chooses a point inside its conditional polygon near the preferred camera ray. The rigid-transform conversion preserved that target, but unified_passage_observation immediately replaced it with the polygon vertex mean. A same-image full/partial merge did the same again. Thus a noncentral point calculated upstream never reached the unified MINCO candidate.

## Change

Preserve the validated partial-only target after its exact-image world transform. When a full observation narrows the current partial polygon, retain that target if it remains inside; otherwise project it to the nearest segment of the convex common polygon. Projection uses the actual 3D plane, including rotated gates. Complete-only detector behavior remains unchanged.

This recovers an existing selection policy rather than establishing a globally optimal racing line. The feasible polygon, physical model, uncertainty and source provenance are unchanged. The selected point may be on the nominal boundary, whose body/tracking/model assumptions still require the executor's independent clearance checks. No velocity limit, arming behavior or flight-authority flag changed.

## Recorded evidence

The Sep 12 decoded shadow recording contains 348 partial-only rectangle publications. All source/world polygon mappings and restored-target containment checks passed. The overwritten point differed from the recorded target by a median 0.08743 m (range 0.01273–0.17130 m).

The reconstructed incoming straight-line segment was shorter on 242 publications and longer on 106. Median distance change was -0.01004 m; extremes were -0.02061 m and +0.00283 m. These are geometric differences, not measured lap-time gains. They do not establish the cause of earlier delays or prove smoother whole trajectories. The camera-ray target is not necessarily the closest point to the VIO body origin or the best point for the next gate.

Audit command: python3 -s ros2_ws/src/racing_planning_ros/tools/audit_partial_target_retention.py <decoded-shadow-json> --output <result-json>. The adjacent report preserves the input hash and summary; full per-publication results are /home/lenovo/uav/analysis/flight-276e6f8-20260912/partial_target_retention.json. This reconstructs geometry from recorded messages; it does not regenerate the full flight or MINCO trajectory.

## Verification

Three new regression cases failed before the fix, demonstrating unwanted recentering for a partial target, an interior merged target, and a narrowed merged region. Those now pass, together with a rotated-plane regression. Total: 35 C++ tests (15 store, 13 observation, 7 MINCO), no failures. Logs: /tmp/partial-target-red.log and /tmp/partial-target-final-tests.log.

An actual isolated ROS node run verifies that a noncentral target from the recorded partial fixture survives through publication and is the first MINCO spline knot. The existing full/partial transitions, bounded complete-source memory, invalidation, one/two/three-gate candidates and ingress checks also pass. This uses synthetic full observations/VIO/timing and is not a hardware flight. Log: /tmp/partial-target-runtime.log; detailed results are included in the adjacent JSON.

## Remaining work

This turn deliberately fixes the observed target loss first. Bounded complete-source memory remains advisory; no new historical target smoothing was added. Joint uncertainty propagation, measured gate inner dimensions and a defensible rectangle in-plane orientation error remain outstanding. The next evaluation should compare whole candidate trajectories and gate transitions before claiming a speed/smoothness improvement or changing execution admission. No NUC deployment or startup was performed.
