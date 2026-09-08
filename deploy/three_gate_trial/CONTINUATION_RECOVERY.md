# Delayed observations and braking continuation recovery

This change follows the 2026-09-08 20:49 three-gate flight. It addresses lost
source-time observations and the speed valley after a successful second-to-third
handoff. It does not increase the configured speed, acceleration, jerk, opening
assumptions, or tracking allowances, and does not deploy or start the aircraft.

## Source-time observation recovery

The raw `/perception/gates/detections` callback previously discarded an image if
its upper local-pose interpolation sample had not arrived. A bounded queue now
retains up to eight messages for at most 40 ms from their original receipt.
Interpolation still uses the original image timestamp and the existing 60 ms
maximum pose bracket. No pose extrapolation or timestamp refresh is introduced.

The queue rejects future, older-than-150-ms, repeated and out-of-order sources.
It discards pending evidence across target-epoch changes, pose-history resets,
clock rollback, overflow, and timeout. Processing happens when a local pose
arrives, on a detection callback, and on the existing control timer.

`/offboard_mission/forward_frame_queue` publishes these transport counters:

`pending, accepted, delivered, expired, invalidated, rejected, deferred, recovered`

Delivered means handed to the observation processing path; it does not mean a
gate was geometrically accepted or confirmed. The trial recorder includes this
topic. Confirmation still requires the existing distinct-frame and geometry
criteria.

An isolated ROS test provides exactly four short-view detections with their
upper poses arriving later. The old node fails to hand off; the new node recovers
all four and completes the two-gate ideal-follower test, with a 0.035 s seam and
minimum seam speed 0.617 m/s. The ordinary observation-order case also passes
(0.052 s, 0.623 m/s). No automatic arm command is sent; PX4 inputs are simulated
on localhost domain 199 and output commands are remapped to test topics.

This does **not** by itself solve the actual 20:49 first-to-second fallback:
the prior source-order reconstruction found only about three eligible frames
even with a 40 ms pose wait. Candidate-guided movement before full confirmation is now implemented as an
opt-in extension described in [CANDIDATE_APPROACH.md](CANDIDATE_APPROACH.md).
Earlier preview of the third gate remains separate work.

## Avoiding a braking valley after the seam

A recorded-geometry regression reconstructs the 20:49 second-to-third start PVA.
The old candidate passes PVA, corridor and dynamics checks, but reaches only
0.0414 m/s forward speed and spends 2.21 s below 0.20 m/s before the next gate.
Its duration is 9.402 s. Merely matching PVA at the seam permits this behavior.

For a continuation request with forward speed above 0.10 m/s and
forward acceleration below -0.10 m/s², the planner checks a conservative forward
speed floor: `min(0.20 m/s, 0.80 * initial_forward_speed)`.

The check uses the stored velocity B-spline control-point convex hull through
the first break beyond the controller gate center plane. It therefore covers
the interval continuously, not just a few sampled velocities. Deliberate braking
at the terminal point beyond the gate remains allowed.

If the original continuation cannot meet this floor, or its two-piece timing
family finds no certified trajectory, the planner tries up to 150 additional
candidates. Each adds an early position knot derived from the initial PVA.
The first 75 recover forward braking; the second 75 are considered only with
at least 0.10 m/s transverse velocity and allow lateral/height motion to settle
before the gate. A bounded timing grid varies approach/departure duration.
Every candidate retains the exact initial PVA, zero terminal derivatives,
original controller tube and full continuous dynamics witness. When an original
stopping witness exists, recovery duration is capped at its duration; otherwise
the configured maximum applies. Failure returns that original witness unchanged
or preserves rejection if no witness exists. Failure of one timing family is
not proof that all trajectories in the original corridor are infeasible.

In the recorded regression the resulting trajectory takes 5.852 s, has sampled
minimum forward speed 0.2243 m/s, and spends no time below 0.20 m/s before the gate.
Translation and yaw rotation of the scenario preserve the result. Nearby speed,
acceleration and height cases exercise improved continuations, original-witness
fallback, and independently checked controller-tube containment.

The timing grid is a bounded candidate search, not a global time optimum or a
proof that every physically feasible scenario has a non-stopping solution.
Initial speed reduced by 10% still uses the original stopping fallback in the
tested neighborhood. The additional +5 cm NED target-height variation, previously rejected by the
two-piece family, now has a fully certified recovery trajectory inside the
unchanged tube. A separate narrow-tube case with excessive transverse stopping
distance remains rejected by both candidate families.

## Verification and evidence

- The earlier queue/forward-recovery package build and all 269 gtest cases (eight executables) pass.
- Queue unit cases: late pose recovery exactly once; source-age/receipt deadline;
  repeated sources; epoch, history reset and clock rollback; bounded capacity.
- Recorded regression: old implementation fails on the full-approach speed
  valley, new implementation passes while retaining independent PVA, endpoint,
  control-point corridor and dynamics checks.
- Frame translation/rotation and six nearby physical variations are covered.
- ROS ideal-follower scenarios test the production detection topic in normal
  and delayed-pose order, including an old-node negative control.

A complete-builder microbenchmark on this WSL host used five warm-ups and 100
calls per scenario. The recorded scenario measured p50 3.77 ms, p95 4.08 ms,
maximum 4.19 ms. The slowest tested fallback case measured p50 7.65 ms,
p95 8.11 ms, maximum 12.05 ms. This includes original candidate construction
and recovery search, but is not a NUC worst-case execution-time guarantee.

Detailed logs and probes are in
`analysis_outputs/handoff_stability_20260908/`, including
`continuation_red.log`, `continuation_duration_probe/`, `delayed_pose_ros/`,
`delayed_pose_ros_old/`, and `flowing_normal_ros/`.

These checks are local software and recorded-geometry evidence. They do not
establish closed-loop flight performance, complete first-to-second continuity,
or NUC timing under concurrent perception/VIO load. Deployment and another
manual-arm trial require separate runtime verification.
