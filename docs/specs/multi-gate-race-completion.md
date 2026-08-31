# Spec: 2026 Autonomous UAV Racing Course Completion

## Objective

Upgrade the proven single/two-gate flight path into a race-level mission that can
complete the 2026 Autonomous UAV Racing obstacle course and land without operator
intervention. The official rules define five obstacle tasks: straight square-gate
crossing (obs1), straight circular-gate crossing (obs2), adjacent double-gate
out-and-back crossing (obs3), lower-frame entry plus vertical somersault around a
crossbar and lower-frame exit (obs4), and a 360-degree orbit around a designated
colored knife flag (obs5).

Obstacle positions, heights, colors, dimensions, and appearance may change for
each event. The system must not depend on hard-coded obstacle coordinates. It may
accept a measured course-topology profile, a committee-published task sequence,
and late supplementary dimensions as configuration, then must localize and
execute each task autonomously. Gate count is also a profile value: the current
six-ring course and a future nine-obstacle course must use the same planner
without recompilation. It must preserve conservative safety limits and retain
enough telemetry to prove which obstacle was selected, completed, rejected, or
lost.

## Rules-Derived Constraints

- The arena is 10 m by 10 m with a 4 m height limit. Obstacles are placed between
  1 m and 3 m high. Exact dimensions and colors are published separately before
  the event.
- Qualification uses obs1 and obs2. Finals use obs1 through obs5. Placement is
  randomized before the run and the aircraft must traverse tasks in the required
  order.
- After the remote takeoff command, the mission must be autonomous. Remote
  takeover is for emergency termination, not normal guidance.
- A run receives time points only after at least three obstacles are completed and
  the aircraft lands in the designated zone. A run is capped at 300 seconds; 60
  seconds or less receives the maximum 960 time points.
- Each round permits three attempts and keeps the best score. Collision after a
  successful traversal halves that obstacle's points; failure to traverse scores
  zero for that obstacle.
- obs1, obs2, obs3, and each knife-flag orbit are worth 100 points; obs4 is worth
  300 points. Takeoff and landing are worth 50 points each.

## Assumptions

1. Obstacle coordinates, heights, and the shape occupying each spatial slot are
   unknown before takeoff. A committee-published task sequence and supplementary
   obstacle dimensions/colors may be supplied as configuration when the official
   rules make them available, but an unknown or empty shape sequence must not
   collapse selection to nearest-gate behavior.
2. Sufficient fresh candidates to fit the current configured leg become
   observable or persist in world-frame tracking during bounded search near the
   previous leg's completion point.
3. The forward-facing D435, OpenVINS, PX4 local position, and vehicle attitude are
   the only navigation inputs.
4. An obstacle is physically unique by its estimated local-frame geometry and
   color/shape identity, not merely by a detector label.
5. Completion means satisfying every configured task-specific completion
   predicate in sequence and reaching the designated automatic landing state.
6. Flight testing remains staged; software tests and bag replay do not authorize
   an immediate full-course real flight, especially not an obs4 somersault.
7. The current test course contains six circular gates. A serpentine profile is
   expressed as runtime per-leg gate counts, for example `[3, 3]` for two legs of
   three and `[3, 3, 3]` for the rules diagram. If the measured six-gate layout is
   different, only this profile changes; no gate coordinate, shape, or height is
   added to code.
8. A terminal-row turn receives an explicit, verified local free-space polygon
   in the same world-frame epoch as the gate tracks. The polygon may come from a
   measured venue profile or a later obstacle-fusion stage. Missing fence returns
   or an empty point cloud never mean that the area behind a gate is free. The
   current fence-free classroom uses a configurable virtual boundary through the
   same contract.

## Architecture

### Perception: candidates, task types, and persistent identities

- Keep shape-specific detection and clearance evaluation in `racing_perception`.
- Add task-level classification for single rectangle, circle, adjacent double
  rectangle, stacked rectangle/crossbar, and colored knife flag. obs5 requires
  RGB color processing; depth-only classification is insufficient.
- Transform every accepted candidate from the camera frame into the PX4 local
  mission frame using time-aligned vehicle pose and calibrated camera extrinsics.
- Maintain short-lived spatial tracks with a monotonically increasing track ID,
  shape, center, plane normal, confidence, and observation age.
- Publish all safe candidates and one explicitly locked target. Do not overload
  the existing single-pose topic with implicit selection semantics.
- Accept an explicit `target_completed`/`target_rejected` control event so the
  detector releases the old lock immediately instead of waiting for timeout.
- Keep a completed-obstacle exclusion region in mission-frame coordinates so a
  retired obstacle cannot be selected again after yawing or repositioning. obs3
  deliberately reuses two openings on one obstacle, so exclusion applies only
  after its complete out-and-back maneuver.

### Mission: task lifecycle and course progression

- Add an explicit task lifecycle: `search -> acquire -> align -> execute ->
  confirm -> retire` with task-specific execution plugins.
- Store the active logical course slot, target ID, spatial lock snapshot, obstacle
  type, geometry, acquisition timestamp, task subphase, and completed targets.
- Select the next spatial slot by configured topology, passability, observation
  stability, exclusion from completed obstacles, reachable turn angle, and
  progress from the last completed task. Identify the maneuver type only after
  spatial selection unless a venue profile explicitly publishes a task sequence.
  Shape alone never determines order.
- Confirm obs1/obs2 crossings from local-frame plane-side transition plus
  clearance/progress, rather than distance travelled along takeoff heading.
- Confirm obs3 only after entry through one opening, a safe turnaround, and return
  through the adjacent opening in the required direction.
- Confirm obs5 from a continuous unwrapped bearing change of at least 360 degrees
  around the correctly colored flag while respecting orbit radius and altitude.
- Confirm obs4 only from the complete lower-entry/somersault/upper-crossing/lower-
  exit sequence; it requires a separately gated attitude/rate-control maneuver.

### Qualification spatial-order contract (current increment)

- Represent the known course topology with runtime `leg_gate_counts` and a
  left/right `sweep_lateral_sign`; do not compile in six gates, nine gates, three
  rows, or any obstacle coordinates. Each configured leg reverses the expected
  horizontal travel direction while every row progresses on the configured
  global sweep side. The measured start position and heading anchor the first
  leg; the last verified crossing anchors the next leg.
- Infer a leg only from fresh, confirmed world-frame tracks that support a
  geometrically consistent horizontal row. Use XY position, course progress,
  straightness, spacing bounds, and transition reachability for ordering. Shape,
  color, and Z height do not participate in spatial order. The selected track's
  current Z remains available to later trajectory generation.
- Enumerate complete current-leg hypotheses. Require one hypothesis to beat all
  alternatives by a configurable score margin. Missing tracks, two equally
  plausible rows, or an extra equally plausible same-row detection returns an
  explicit `NeedMoreEvidence` or `Ambiguous` result with no target; it never falls
  back to the legacy nearest-forward candidate. Candidate count and hypothesis
  enumeration have hard resource caps, and configured first/adjacent-leg
  corridor ranges must not overlap.
- A selected target is locked as logical `(leg, slot)` plus a world-frame spatial
  snapshot, not only as a detector track ID. Track-ID loss or shape
  reclassification may rebind the same slot only when exactly one fresh track is
  geometrically compatible. Rebinding never counts a crossing or advances the
  mission.
- Do not activate a future leg until every slot in the active leg has an
  independently verified plane crossing. A wrong, duplicate, or stale crossing
  event is rejected; the expected index advances exactly once for the locked
  slot.
- This increment is a deterministic `racing_planning` core with unit tests. It
  remains disconnected from the flight controller and cannot authorize takeoff;
  ROS messages, controller consumption, and staged NUC integration are later
  increments after the pure contract passes adversarial tests.

### Guidance: turns, task maneuvers, and bounded search

- Derive each leg heading from the locked gate center/normal; do not reuse
  `home_heading` for every leg.
- Before crossing the terminal gate of a leg, plan the post-gate maneuver against
  a fresh local free-space snapshot. Do not use one fixed turn radius or blindly
  continue forward after the gate.
- Evaluate candidates in performance order: a continuous flowing turn, a
  reduced-speed compact turn, then a cross-brake-yaw-translate maneuver. If the
  next leg is not yet uniquely known, produce a bounded post-gate safe-stop plan
  and defer the directional turn instead of guessing a row.
- Compute a gate-crossing speed cap from command/estimator latency, configured
  braking acceleration, lateral-acceleration/curvature limits, and available
  post-gate depth. Shrinking verified space may reduce speed or change maneuver
  type; it must never increase the speed cap.
- Hold the terminal-gate altitude during this planar turn increment. A later
  next-gate approach may change altitude only under its own vertical corridor and
  ceiling checks; the turn planner must not assume that climbing or descending is
  an unobserved escape route.
- Slew yaw at a configurable maximum rate while holding a safe position and
  altitude.
- When no target is visible, execute a bounded yaw search centered on the last
  leg heading. Widen the search in stages and retain a timeout/abort path.
- Approach and cross along the active gate normal while continuing bounded visual
  servo correction up to the configured minimum distance.
- Implement obs3 as a geometric multi-segment maneuver around one double-gate
  track and obs5 as a closed orbit around a flag axis.
- Treat obs4 as a separate high-dynamic controller using attitude/rate and thrust
  setpoints with entry-state gates, abort criteria, and post-maneuver recovery.
  The existing position-setpoint controller must not attempt to approximate the
  somersault.
- Reject targets requiring a turn or displacement outside configured vehicle and
  course limits; do not silently command an unreachable maneuver.

### Safety: arena-aware boundaries

- Replace the launch-file-only `4.2 m` radial assumption with an arena-frame
  polygon geofence, calibrated arena yaw/origin, `max_leg_length_m`, a hard
  `max_altitude_m`, and `dynamic_corridor_margin_m`.
- The official competition profile is a 10 m by 10 m rectangle with a 4 m
  ceiling, but these values are never compiled into control logic or used as the
  classroom default. Every run loads an explicit venue profile. Flight margins
  reduce, never enlarge, that profile. A start-centered circle is not an adequate
  arena boundary for the competition profile.
- The active local corridor is the union of a safety bubble around the current
  vehicle hold point and a bounded corridor to the confirmed target plane.
- Treat the turnaround input as a revisioned sequence of verified convex safe
  corridors, not merely an outer venue outline. Derive those corridors
  conservatively from the measured venue and local obstacle evidence, and shrink
  them by the propeller-inclusive horizontal airframe radius, tracking margin,
  and boundary-source uncertainty.
- Generate, validate, record, and sample one canonical time-indexed piecewise
  polynomial trajectory. Prove the whole continuous polynomial remains within
  its assigned convex corridors and derivative limits; endpoint-only or sampled-
  polyline checks are not sufficient.
- Require a matching world-frame epoch and explicit validity interval for dynamic
  free-space data. Bind every returned plan to the snapshot revision, epoch, and
  `valid_until` value so a changed or expired map revokes downstream execution.
  A stale/mismatched boundary may still support no motion; it cannot authorize a
  turn. A static venue profile must be explicitly marked by a mission-scoped
  validity interval rather than inferred from sensor silence.
- Include the measured pre-gate position, velocity, acceleration, estimator
  epoch, yaw/yaw rate, bounded state uncertainty, and timestamp. A reduced
  gate-plane speed is usable only when the same continuous candidate proves it
  can be reached before the gate.
- If no full directional turn is safe but a complete pre-gate-to-post-plane stop
  trajectory is safe, cross only on that verified trajectory and hold there.
  Otherwise remain before the gate. Never substitute an unchecked turn or a
  crossing-speed cap that the current vehicle state cannot reach.
- A detected object cannot expand the corridor until it is stable, passable, and
  locked; one noisy depth frame must never enlarge the flight envelope.
- Position/estimator failure, Offboard loss, global-boundary violation, search
  timeout, or repeated target rejection transitions to the existing controlled
  abort/landing policy.

### Observability

Publish and record:

- mission task index and completed count;
- active target ID, shape, center, normal, confidence, and age;
- target acquisition, rejection, crossing, and retirement events;
- search center yaw, commanded yaw, and search phase;
- boundary type, current allowance, and violation reason;
- current task type/subphase and task-specific proof state;
- PX4 position reset counters and coalesced in-flight relocalization count.

## Delivery Phases

1. **Qualification baseline:** unknown-position obs1/obs2 selection, ordered
   multi-obstacle navigation, arena polygon geofence, designated landing, and
   three-or-more-obstacle completion under the 300-second cap.
2. **Finals navigation:** task sequence configuration, robust mixed-type tracking,
   obs3 adjacent-frame out-and-back, and obs5 color-targeted 360-degree orbit.
3. **High-dynamic finals maneuver:** obs4 detection, maneuver simulator, attitude/
   rate controller, recovery and abort logic, then restrained/tethered validation
   before any free-flight attempt.
4. **Time optimization:** only after completion reliability; target a total time
   below 60 seconds without weakening clearance, estimator, or geofence gates.

### Classroom and simulation profiles

- `classroom`: explicit measured length, width, ceiling, takeoff pose, landing
  pose, and safety margins; supports one or more available obs1/obs2 obstacles.
- `qualification_sim`: official-size or scaled synthetic course with at least
  three obs1/obs2 tasks, randomized placement, and designated landing.
- `competition`: venue-measured arena transform and dimensions, official task
  sequence, and supplementary obstacle parameters.
- A one/two-obstacle classroom run validates only the exercised capabilities. It
  is not evidence of complete qualification-course success.

## Qualification Implementation Tasks

- [x] Task 1: Add a configurable obs1/obs2 task sequence and perception target-
  release protocol.
  - Acceptance: only candidates matching the current task shape can lock; crossing
    advances exactly once and releases the old perception lock.
  - Verify: perception unit tests, mission-controller unit tests, launch-contract
    tests, and package builds.
  - Files: perception tracker/node/tests and mission node/controller/tests.
- [x] Task 2: Replace home-heading-only crossing with per-leg heading and bounded
  yaw search.
  - Acceptance: a synthetic course with at least one 60-degree turn reacquires,
    aligns, crosses, and advances without target hopping.
  - Verify: deterministic mission-controller state and yaw-slew tests.
  - Files: mission controller header/source/tests and ROS wrapper parameters.
- [x] Task 3: Add a configurable arena geofence and configured landing
  zone while retaining safe legacy defaults.
  - Acceptance: targets cannot expand beyond the explicitly configured arena or
    altitude limit; final completion flies to and lands at the configured zone.
  - Verify: boundary/landing unit tests and launch-contract tests.
  - Files: mission controller header/source/tests and bringup launch/config tests.
- [x] Task 4: Publish and record task decisions and PX4 relocalization metrics.
  - Acceptance: bags contain task index/type, target lifecycle, boundary state,
    reset counters, and coalesced in-flight relocalization count.
  - Verify: node/launch contract tests and a synthetic bag inspection.
  - Files: mission node, bag launch, and their contract tests.
- [ ] Task 5: Run regression, replay, and synthetic qualification acceptance.
  - Acceptance: existing single/two-gate evidence remains valid and a randomized
    three-or-more-obstacle obs1/obs2 scenario lands under 300 simulated seconds.
  - Verify: full repository tests, ROS build/test, retained replay report, and
    simulated mission report.
  - Files: test/replay tooling and acceptance documentation only.
  - Status: local regression, metric-bag inspection, and seeded five-gate
    synthetic completion pass. Historical NUC bag replay remains pending because
    the recorded NUC address was unreachable on 2026-08-21.
- [x] Task 6: Add a shape/height-independent serpentine spatial-order core.
  - Acceptance: runtime profiles support the current six-gate course and the
    future three-by-three course; randomized input order, shape labels, and Z
    values do not change the selected spatial slots.
  - Fail closed: incomplete rows, competing rows, plausible same-row false
    positives, stale tracks, and non-unique ID rebinding produce no new target.
  - Verify: pure `racing_planning` unit tests for leg inference, target locking,
    verified crossing, direction reversal, completed exclusion, and adversarial
    ambiguity. No flight-controller or ROS-topic integration belongs to Task 6.
  - Files: planning header/source/tests, package CMake, and this specification.
- [ ] Task 7: Add an adaptive terminal-row turnaround core.
  - Acceptance: given measured PVA state, a terminal gate, an optional uniquely
    validated next-leg approach, and fresh verified convex corridors, return one
    canonical continuous polynomial candidate for a flowing turn, reduced-speed
    compact turn, stop-yaw-translate turn, or bounded safe stop. Return its
    crossing state, duration, polynomial coefficients, time-aligned yaw schedule,
    maneuver phases, certified derivative/clearance bounds, and latest start time.
  - Authority separation: a next-leg preview carries its own unique-evidence ID,
    revision, world epoch, and validity interval and never grants gate-crossing
    authority. Both the preview and free-space evidence identify the locked
    terminal-gate ID and terminal revision that produced them. The candidate
    records every source revision/epoch/expiration and remains non-authoritative
    until downstream compares them with authoritative current frame, clock, and
    source-revision registries immediately before sampling.
  - Adaptation: decreasing post-gate clearance first reduces crossing speed and
    turn depth, then changes maneuver type. It produces no directional turn when
    the next leg is unavailable and no motion plan when the minimum post-plane
    swept envelope is unsafe.
  - Fail closed: stale/mismatched state or evidence, non-finite dynamics,
    unreachable gate-plane state, invalid/non-convex corridors, continuous-curve
    containment or derivative failure, insufficient remaining snapshot lifetime,
    and exhausted total work/deadline budgets produce no turn candidate.
  - Verify: pure `racing_planning` tests for PVA continuity, pre-gate reachability,
    wide/close/infeasible corridors, preview evidence expiry, certified polynomial
    containment, terminal zero-state fallback, translational and yaw-rate limits,
    cross-maneuver speed monotonicity, numeric fuzzing, and fixed work budgets.
    Candidate-search exhaustion must remain distinct from proven infeasibility.
    Then replay retained bags and run shadow/SITL validation. No ROS/controller
    connection or armed flight belongs to Task 7.
  - Trajectory backend: follow ADR-004. Adapt the pinned MIT MINCO core after the
    compatibility spike; do not import the ROS 1 GCOPTER or Fast-Racing nodes.
  - Files: continuous trajectory/validation headers, sources and tests; dependency
    lock/notices; package CMake; ADR-004; and this specification.

## Commands

Development and tests run from the repository root in WSL:

```bash
source /opt/ros/humble/setup.bash
source /home/lenovo/uav/px4_msgs_ws/install/setup.bash
colcon build --base-paths ros2_ws/src --packages-select \
  racing_planning racing_perception racing_px4_control racing_bringup \
  --symlink-install
pytest -q ros2_ws/src/racing_perception/test
colcon test --base-paths ros2_ws/src --packages-select \
  racing_planning racing_px4_control racing_bringup \
  --event-handlers console_direct+
colcon test-result --verbose
```

The qualification launch interface remains compatible with gate-count testing,
while the competition interface adds a task sequence and arena profile:

```bash
ros2 launch racing_bringup gate_alignment.launch.py \
  enable_circle_detection:=true \
  task_sequence:=obs1,obs2 \
  arena_polygon_forward_right_m:="$ARENA_POLYGON" \
  landing_forward_offset_m:="$LANDING_FORWARD_M" \
  landing_right_offset_m:="$LANDING_RIGHT_M"
```

`ARENA_POLYGON` is a measured list of forward/right coordinate pairs relative
to the takeoff heading, for example a four-corner classroom boundary. It is
deliberately supplied at launch time rather than embedded in code. An empty
value retains the legacy radial boundary. The task sequence may contain only
the obs1/obs2 obstacles currently available in the classroom; complete-course
acceptance still uses at least three randomized tasks in simulation.

Until Task 6 is integrated, leaving `task_sequence` empty still exercises the
legacy full-rotation/nearest-candidate behavior and is not sufficient evidence
for a multi-row race flight. The Task 6 core instead consumes a runtime
`leg_gate_counts` profile and fails closed when spatial order is not unique.
After a crossing, completed-slot geometry remains excluded in VIO-world
coordinates so a full turn cannot count the back side of an already-completed
gate. A VIO position reset can shift this local coordinate frame, so reset
metrics must still be inspected during staged flight acceptance.

Qualification bags also record `completed_gate_count`, `relocalization_count`,
`reset_counters`, `boundary_ok`, and `mission_elapsed_s` under the
`/offboard_mission` namespace. `reset_counters` is ordered as PX4 XY position,
Z position, XY velocity, Z velocity, and heading. Counter changes received in
the same local-position sample are coalesced into one relocalization event; a
counter jump larger than one contributes the largest modular jump observed in
that sample.

## Project Structure

- `ros2_ws/src/racing_perception/racing_perception/`: detection, multi-candidate
  tracking, target identities, and target-lock protocol.
- `ros2_ws/src/racing_perception/test/`: pure geometry, association, exclusion,
  and selection tests.
- `ros2_ws/src/racing_planning/`: ROS-independent track persistence, serpentine
  spatial ordering, turnaround evidence/trajectory primitives, with adaptive
  maneuver selection planned under Task 7.
- `ros2_ws/src/racing_planning/test/`: deterministic ordering, ambiguity,
  locking, and progression tests.
- `ros2_ws/src/racing_px4_control/`: target lifecycle, per-leg guidance, search,
  dynamic corridor, and flight safety logic.
- `ros2_ws/src/racing_px4_control/test/`: deterministic mission-state tests.
- `ros2_ws/src/racing_bringup/`: launch arguments, topic contracts, and bag topics.
- `docs/specs/`: behavior contract and staged flight acceptance criteria.

## Code Style

Keep decision logic deterministic and independent of ROS wrappers. ROS nodes
translate messages into validated domain types; pure classes own association,
selection, and mission transitions.

```cpp
if (task_completion_confirmed(telemetry, active_task_)) {
  completed_target_ids_.insert(active_task_.target_id);
  transition(MissionState::TaskSearchHold, now_s);
}
```

Use explicit SI-unit suffixes (`_m`, `_m_s`, `_rad`, `_s`) and reject non-finite
inputs at module boundaries.

## Testing Strategy

1. Unit tests first for spatial association, completed-gate exclusion, candidate
   ranking, configurable six/nine-gate topology, ambiguous-row fail-closed
   behavior, turn-angle bounds, plane crossing, yaw slew, and dynamic corridors.
2. Mission integration tests for ordered mixed tasks with lateral, vertical, and
   heading offsets; duplicate detections must not increment count.
3. Recorded-bag replay tests using the successful one/two-gate bags before new
   hardware flights; existing successful behavior must remain valid.
4. Simulation or deterministic synthetic replay for qualification and finals task
   sequences, including large turns, transient loss, simultaneous candidates,
   obs3 out-and-back, obs5 orbit, and obs4 high-dynamic recovery.
5. Staged real flights: single-gate regression; three-or-more obs1/obs2 tasks and
   designated landing; obs3; obs5; and only then restrained obs4 validation.

## Boundaries

- Always: preserve a global hard geofence, require stable target confirmation,
  record mission decisions, write failing tests before behavior changes, and keep
  each increment buildable.
- Ask first: change venue safety dimensions, camera extrinsics, PX4 estimator
  parameters, or proceed to armed real-flight validation.
- Never: remove estimator/Offboard failsafes, let one detection enlarge the flight
  boundary, count a task only from elapsed distance, or claim real-flight success
  from unit tests/simulation.

## Success Criteria

1. A deterministic qualification scenario with at least three randomized obs1/
   obs2 obstacles, lateral/vertical offsets, and a heading change of 60 degrees or
   more completes and lands in the designated zone under 300 seconds.
2. Distinct IDs are retired exactly once; duplicate and previously completed
   detections never increment the completed count, except obs3's explicitly
   modeled paired-opening subphases.
3. Simultaneously visible gates do not cause target hopping after acquisition.
4. Crossing follows the active gate plane/normal, not the takeoff heading.
5. A stable target may extend only the dynamic local corridor; the vehicle never
   exits the active venue profile's arena polygon, altitude ceiling, or per-leg
   limit.
6. Target loss produces bounded search and reacquisition; timeout produces a
   controlled landing with an explicit reason.
7. Existing single-gate and two-gate regression tests and bag replays still pass.
8. obs3 and obs5 have independent task-proof tests and staged flight evidence;
   obs4 has simulator, restraint, entry-gate, abort, and recovery evidence before
   free flight.
9. Final hardware acceptance is five consecutive full configured-course
   completions with full bags, no collision, no operator takeover, no severe VIO
   reset, designated-zone landing, and automatic terminal shutdown.
10. The same spatial-order binary accepts a six-gate classroom profile and a
    nine-gate competition profile. Randomized shape labels and heights leave the
    logical order unchanged; incomplete or non-unique evidence leaves the target
    unset.

## Open Questions Requiring Venue Confirmation

1. Supplementary obstacle dimensions, colors, and the safe operational altitude
   below the official 4 m ceiling.
2. The committee-published task order and how it is communicated before a run.
3. Minimum/maximum obstacle spacing and whether multiple current/future tasks can
   be visible at the same time.
4. Required obs4 somersault direction, minimum clearance, judging tolerance, and
   whether a safer trajectory variant is accepted.
5. Arena-frame calibration procedure and exact takeoff/landing-zone dimensions.
