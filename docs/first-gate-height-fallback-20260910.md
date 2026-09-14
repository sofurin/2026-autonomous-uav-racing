# First gate climb and planning fallback — 2026-09-10

## Observed failure

Flight bag `gate_alignment_20260910_195851_993700`, deployed revision `54d1b51`.
Relative to takeoff, the first approach request at +2.82 s had approximately
0.57 m/s upward velocity and was rejected. Confirmed crossing retries then failed
corridor containment (continuous verifier status 8). No first-gate spline executed.
The position-mode takeoff continued commanding 1.5 m; search began at +5.64 s
and raised the target to 1.878 m before interruption. Actual height reached
1.705 m; the source-aligned estimated gate center was about 1.192 m.
This evidence supports a commanded climb problem, not an observed setpoint overshoot.

## Change

- Failed confirmed crossing construction can retry a bounded stopping approach.
- If the original single segment fails, try a two-segment approach to separate
  early vertical braking from horizontal approach. All original corridor,
  standoff, speed, acceleration, jerk and orientation checks remain.
- A consistently observed lower first gate limits ordinary takeoff and search
  altitude. The candidate ceiling is the larger of gate center + 0.10 m and
  current height + upward speed * 0.10 s + v²/(2a), with a=min(1, configured
  planner acceleration). It only tightens within the ordinary takeoff target.
  This estimates braking room; it is not a guarantee of actual PX4 stopping distance.
- Keep this restriction through stale/missing vision and ordinary alignment
  transitions. Clear it on frame invalidation, restart and explicit conflicting
  target evidence. Retained height is not authorization to cross on stale vision.
- Do not clip active spline trajectories or modify later-gate admission limits.

## Validation

348 C++ tests across 11 executables pass. A regression reproduces the lost height
restriction after alignment and dropout, with vertical search enabled; it passes
with preservation across alignment. Recorded-request reconstruction now yields
a valid 2.7615 s stopping approach under unchanged constraints. Reconstruction
uses recorded telemetry and source-frame transforms; it is not an exact worker
request recording. A separate orientation-infeasible request remains rejected.

Local real ROS node/worker with synthetic perception and ideal follower passed:
fast ascent (1.01 m/s below 0.65 m, then 0.57 m/s) to approach and crossing;
single detection to stopping approach without crossing; and no detection to
ordinary takeoff. Fast-profile entry was at 0.736 m with 0.57 m/s upward velocity.
An initial constant-1.01 m/s experiment did not achieve approach handoff: it
exceeded the existing approach velocity limit and used alignment before crossing.
No bounds were loosened to make that case pass. These are interface regression
checks, not a flight-dynamics simulation or prediction of race time.

Validation artifacts remain under
`analysis_outputs/firstgate_20260910_195851/height_fix_validation/`.
This revision has not been deployed or flown.
