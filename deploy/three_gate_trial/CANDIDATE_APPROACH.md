# Candidate-guided acquisition between gates 1 and 2

## Problem and resulting behavior

The 20:49 flight reconstruction has too few short-view frames to confirm the
second gate before leaving the first. Waiting for full confirmation therefore
keeps the original stopping tail, followed by visual search. A second issue is
that a PVA-continuous handoff can still develop a later speed valley.

With the opt-in `planner_candidate_approach:=true`, two consistent complete
rectangle frames can instead prepare a bounded approach to the second gate.
This uses early visual information to adjust height/position while the usual
fresh selected-guidance and planner-observation checks acquire the next gate.
Only that confirmation path can start crossing. The approach itself leaves the
epoch, completed-gate count and crossing lock unchanged.

The option requires the existing remembered/continuous controller-aligned trial.
It defaults to false in the controller, node and all three launch layers. It has
not been enabled on the aircraft by this local change.

## Evidence and trajectory conditions

- Two distinct sources span at least 30 ms, with complete rectangle geometry,
  quality at least 0.6, center difference at most 8 cm and normal difference at
  most 0.10 rad. The four-frame confirmed-preview criteria remain unchanged.
- Existing source-pose conversion and bounded late-pose queue apply. No timestamp
  refresh, extrapolation, or repeated-frame evidence is introduced.
- Preparation uses a source no older than the crossing policy limit (currently
  0.20 s). Adoption rechecks identity, geometry, age at most 0.8 s, current PVA,
  tracking/VIO state, arena limits and the future seam.
- Only the first rectangle-to-second rectangle pair is eligible. Pair spacing
  must project between 1 and 4 m with transverse separation at most 1 m. Normal
  alignment with the current gate is within 0.35 rad; alignment with the current
  heading remains within 0.20 rad. The larger pair angle admits the reconstructed
  20:49 height/pitch geometry and is not a crossing-tube relaxation.
- The endpoint is at least 0.90 m before the candidate plane; its displacement
  from the seam is capped at 1.2 m. Every spline control point stays after the
  cleared first-gate plane and before the candidate standoff plane. This latter
  condition is also independently checked by the mission at worker-result
  adoption, rejecting a crossing witness even if its ID and initial PVA match.
- The spline preserves initial position/velocity/acceleration, ends at zero
  velocity/acceleration, has no backward component along the first gate normal,
  and passes the existing continuous dynamics certificate. These mathematical
  bounds and arena checks are not an obstacle-map/free-space certificate.
- Conflicting or ambiguous observations invalidate preparation. Full confirmation
  before the first-gate exit supersedes a pending candidate request; old worker
  IDs cannot replace its result. Without reacquisition, search starts at the new
  endpoint rather than jumping back to the old stopping-tail endpoint.

## Height-changing handoff recovery

The first isolated ROS scenario exposed a 0.60 s delay while an already moving,
height-changing state repeatedly failed the old two-piece crossing corridor.
It eventually accepted a slower state and reached only 0.119 m/s forward speed.
Checking just the seam hid this later valley.

The planner now also tries fully certified recovery candidates when the original
two-piece family fails. A second bounded knot/timing family accounts for
transverse motion before the gate. The initial PVA, controller tube, speed,
acceleration and jerk checks remain the same. The continuous velocity-control
hull floor is `min(0.20, 0.80 * initial_forward_speed)` through the gate plane.
The search is bounded, not a global optimum or a guarantee of uninterrupted
flight with arbitrary observation gaps. Existing stopping fallback remains when
no certified flowing candidate is found.

This follows the useful principle in the teammate planner: carry trajectory PVA
and nonzero feedforward through the handoff, using early target information for
approach. It does not copy its more aggressive one-observation crossing setting
or claim its current parameters were used in a particular historical success.

## Local verification

- Package build and all 280 gtest cases across eight executables pass.
- The actual 20:49 two-frame/first-exit geometry admits a 2.345 s bounded approach,
  ending at NED z about -1.606 m from an initial -1.157 m. This is reconstructed
  geometry, not a closed-loop replay or proof of camera visibility.
- Isolated localhost ROS domain 199, production detection topic, ideal follower:
  exactly two brief detections, then synthetic selected-target reacquisition as
  height approaches the next gate. First-clear to approach adoption: 0.035 s.
  Fresh-observation run: first-clear to crossing handoff 1.168 s; to second plane
  3.569 s; minimum forward speed over that whole interval 0.267 m/s. No search
  hold or alignment state interrupts that interval.
- Before recovery, the same scenario took 3.984 s to the second plane and reached
  0.119 m/s forward speed. These wall-clock ROS runs have small scheduling/follower
  differences; the deterministic PVA regression independently covers the failure.
- With no further selected observation, the aircraft model stops at least 0.90 m
  before gate 2 and enters search hold with only one gate counted.
- Ordinary fully confirmed preview still completes two gates with a 0.054 s
  handoff and minimum seam speed 0.617 m/s.
- Regression variations cover speed +/-5%, target height +/-2 cm, translated/yaw
  rotated frames, and rejection when transverse stopping distance exceeds the
  original tube. Earlier second-to-third recorded regression remains 0.224 m/s
  minimum forward speed, versus 0.041 m/s before recovery.
- All ROS command outputs are remapped to test topics. Simulated PX4 status is
  used; no automatic arming command is sent and no hardware node is launched.

The no-reacquisition test was corrected to stop publishing new guidance-error
messages when invisible. Publishing false validity while also publishing fresh
geometry is a contradictory test input: the production acquisition logic can
intentionally consume new unseen geometry events. Its initial failed assertion
and the earlier pose-bracket negative run are retained in the evidence folder.

A WSL complete-builder benchmark (5 warmups, 100 calls per case) measured the
new height-changing fixture at p50 6.61 ms, p95 7.98 ms, maximum 8.62 ms. Across
eight tested cases the maximum was 10.57 ms. This is not a NUC timing guarantee
under concurrent VIO/perception load.

Evidence: `analysis_outputs/candidate_approach_20260908/`, especially
`flowing_fresh_reacquire_ros`, `no_new_observation_ros`, `normal_confirmed_ros`,
`builder_benchmark.log`, and `final_ctest.log`.

Deployment and closed-loop flight validation remain outstanding. Actual first
and second gate visibility, missed detections, VIO/tracking clock slowdowns and
NUC scheduling can still require a stop. Earlier third-gate preview and wider
speed/acceleration limits are separate further optimizations.
