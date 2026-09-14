# Three-gate MINCO execution prototype — physical admission still blocked

## Requested scope

The operator requested planner takeover for the first three gates. The intended
trial retains the successful controller's takeoff, acquisition and alignment;
MINCO owns each of the three crossing trajectories, and the third gate is
followed by the existing descent/landing sequence. There is no row transfer,
fourth gate or command arming. A missing planner trajectory must not silently
fall back to the old crossing and be counted as planner success.

## Implementation

- Isolated branch `codex/three-gate-planner-takeover-20260907`, based on deployed
  controller `f164e49`. Planning and message packages are exact copies of
  `980319e`; planning is identical to the deployed `c3acf95` package. The large
  dependency import is reuse of existing code, not a new planner implementation.
- An opt-in controller mode subscribes to the existing unified shadow output.
  Candidate geometry is converted using the odometry bridge's `(y,x,-z)` mapping,
  with source time converted from camera to IMU time. This does not establish a
  calibrated transform to the fused PX4 origin; disagreement with the current
  controller target is independently rejected at 0.15 m. Physical rollout must
  additionally validate that alignment over the supported flight envelope.
- Adoption requires a matching epoch, a fresh source (0–0.2 seconds), a settled
  start, complete geometry and nonempty error diagnostic with known bounds.
  It rebuilds the existing global MINCO trajectory from the current controller
  PVA through the shadow target to a stop 0.5 m past that gate. It does not execute
  interpolated plotting samples or claim to execute the identical shadow curve.
- Bounded duration search obtains an independent continuous spline witness for
  speed <=0.65 m/s, acceleration <=0.60 m/s² and a conditional eroded aperture
  tube. Numeric endpoint mismatch must be <1e-7 before certification against
  the exact realized endpoints. The witness is a mathematical trajectory check,
  not proof of vehicle tracking, attitude, real-world free space or flight safety.
- The accepted trajectory is immutable through the crossing. Later camera
  dropout does not replace it with a different gate. Position-only references
  advance at 50 Hz with an 0.08 m lead budget; exceeding that tracking allowance
  invokes the existing fault/landing path. VIO warning holds progression. The
  original VIO, estimator, Offboard, boundary and RC landing checks remain.
- Completion requires both the end of the trajectory and the existing endpoint
  position criterion. `/offboard_mission/planner_active` and `planner_status`
  distinguish accepted execution from search/hold and rejection.
- The inactive default preserves the prior 10 Hz controller behavior.

## Why the ROS adapter is deliberately not flight-enabled

The existing `UnifiedPassageShadow` describes conditional **assumed** opening
geometry. `GateDetection.msg` explicitly calls opening dimensions nominal course
configuration, not measured inner boundaries. No currently integrated producer
establishes the required physical aperture, body projection and free approach/
departure region. Accordingly `planner_policy.geometry_verified` is **false in
the ROS node**, and is not exposed as a parameter. The core's true setting is
used only with synthetic verified test fixtures. Setting `enable_planner_three_gate`
does not remove this blocker or authorize current assumed observations.

The operator correctly stated that competition gate dimensions are unknown.
Do not ask them to invent dimensions or turn nominal values into measurements.
The earlier conversation records **330×330×150 mm measured dimensions, including
rotating propellers and protrusions**, and their requested **400×400×200 mm padded
body box**. The current live shadow instead uses a 400×400 mm plane body footprint.
Changing the height from 400 to 200 mm by itself is not a valid repair: the 3-D
body's projected envelope changes with flight attitude, gate orientation and
body/reference-point offsets.

The September 7 21:57 successful flight provides 86, 79 and 159 candidates for
gates 1–3 (324 total). All use `nominal-assumed-20260906-live-shadow-only`.
Only one third-gate candidate has a nonempty positional diagnostic with known
angular bounds. The first two gates have no such candidate. This is a message
admission audit, not a closed-loop replay or proof that the actual gates are too
small. Depth samples from all three gates were extracted for follow-up; missing
depth returns must remain unknown, not be filled as free space.

## Verification and staging

- Five pure planner tests cover continuous dynamics/corridor acceptance and
  rejection of unverified, stale/future, wrong-epoch, fourth-gate, partial,
  malformed, unknown-error and outside-corridor input.
- Six mission integration tests cover three synthetic planner crossings followed
  by descent, no silent legacy fallback, tracking-fault landing, VIO hold,
  RC/disarm race, stale data, and rejection of automatic-arm or six-gate trial
  configuration. The synthetic test feeds the previous commanded position back
  as measured position; it is not a PX4/SITL or vehicle dynamics simulation.
- The 135-case mission test binary passes with the new cases. The existing
  six-gate suite and the planning package's 14 CTest targets also pass locally.
- NUC source/build staging location:
  `/root/docker_ws/candidate_worktrees/three-gate-planner-takeover-20260907`.
  This is a candidate staging directory, not the active flight deployment.
- NUC build and all three control CTest targets passed. An isolated localhost
  ROS domain 203 startup probe observed `standby` and
  `waiting_for_verified_observation`, with zero trajectory, vehicle-command or
  Offboard-mode publications over five seconds. The probe process was stopped.
  It did not request mission start, arming, or connect to the flight domain.
- A post-build fingerprint audit verified every file in the successful flight
  release manifest remains unchanged. Candidate test results, source hashes and
  executable hash are stored in `staging_manifest.json` in the staging root.
- Successful flight rollback remains:
  `/root/docker_ws/deployments/vio-imu-time-09645c1/runtime/launch_standby.sh`.

## Outstanding work before the requested actual three-gate flight

1. Integrate a measured visible-aperture/free-space producer without assumed
   competition dimensions; retain missing boundaries/depth as unknown.
2. Use the confirmed 3-D body envelope and evaluate attitude, transform,
   localization, tracking and command timing budgets over the swept motion.
3. Validate the VIO-to-PX4 frame alignment and physical admission with the saved
   first/second/third-gate evidence, then perform a dynamics/SITL or equivalent
   tracking validation. Only then connect verified evidence to adoption.
4. Record planner authority/status in the mission bag before a three-gate
   experimental flight. Final arming remains the operator's RC action.

Do not describe this prototype, its staging, its mathematical witness or its
synthetic tests as a completed real-flight planner takeover.
