# Spec: Unknown-Course Multi-Gate Race Completion

## Objective

Upgrade the proven single/two-gate flight path into a race-level mission that can
discover, identify, approach, cross, and retire at least four sequential gates,
then land without operator intervention. Gates may be rectangular or circular,
may have lateral and vertical offsets, and may require a substantial heading
change between legs.

The system must not depend on hard-coded gate coordinates or a fixed shape order.
It must preserve conservative safety limits and retain enough telemetry to prove
which gate was selected, crossed, rejected, or lost.

## Assumptions

1. The course is unknown before takeoff; no gate coordinates or shape sequence are
   supplied to the vehicle.
2. At least one valid next gate becomes observable from a bounded search near the
   previous crossing point.
3. The forward-facing D435, OpenVINS, PX4 local position, and vehicle attitude are
   the only navigation inputs.
4. A gate is physically unique by its estimated local-frame center and plane
   orientation, not merely by shape.
5. Completion means crossing `gate_count` distinct gates in traversal order and
   reaching the automatic landing terminal state.
6. Flight testing remains staged; software tests and bag replay do not authorize
   an immediate four-gate real flight.

## Architecture

### Perception: candidates and persistent identities

- Keep shape-specific detection and clearance evaluation in `racing_perception`.
- Transform every accepted candidate from the camera frame into the PX4 local
  mission frame using time-aligned vehicle pose and calibrated camera extrinsics.
- Maintain short-lived spatial tracks with a monotonically increasing track ID,
  shape, center, plane normal, confidence, and observation age.
- Publish all safe candidates and one explicitly locked target. Do not overload
  the existing single-pose topic with implicit selection semantics.
- Accept an explicit `target_completed`/`target_rejected` control event so the
  detector releases the old lock immediately instead of waiting for timeout.
- Keep a completed-gate exclusion region in mission-frame coordinates so a
  crossed gate cannot be selected again after yawing or repositioning.

### Mission: target lifecycle and course progression

- Add an explicit target lifecycle: `search -> acquire -> align -> approach ->
  cross -> confirm_crossing -> retire`.
- Store the active target ID, gate center, gate normal, acquisition timestamp, and
  completed target IDs.
- Select the next candidate by passability, observation stability, exclusion from
  completed gates, reachable turn angle, and forward progress from the last
  completed gate. Shape alone never determines order.
- Confirm crossing from local-frame plane-side transition plus clearance/progress,
  rather than distance travelled along the original takeoff heading.
- Count a gate only once and only after confirmed plane crossing.

### Guidance: turns and bounded search

- Derive each leg heading from the locked gate center/normal; do not reuse
  `home_heading` for every leg.
- Slew yaw at a configurable maximum rate while holding a safe position and
  altitude.
- When no target is visible, execute a bounded yaw search centered on the last
  leg heading. Widen the search in stages and retain a timeout/abort path.
- Approach and cross along the active gate normal while continuing bounded visual
  servo correction up to the configured minimum distance.
- Reject targets requiring a turn or displacement outside configured vehicle and
  course limits; do not silently command an unreachable maneuver.

### Safety: course-aware boundaries

- Replace the launch-file-only `4.2 m` assumption with named course parameters:
  `max_course_radius_m`, `max_leg_length_m`, `max_altitude_m`, and
  `dynamic_corridor_margin_m`.
- The global hard radius remains mandatory and configurable for the actual venue.
- The active local corridor is the union of a safety bubble around the current
  vehicle hold point and a bounded corridor to the confirmed target plane.
- A detected object cannot expand the corridor until it is stable, passable, and
  locked; one noisy depth frame must never enlarge the flight envelope.
- Position/estimator failure, Offboard loss, global-boundary violation, search
  timeout, or repeated target rejection transitions to the existing controlled
  abort/landing policy.

### Observability

Publish and record:

- mission gate index and completed count;
- active target ID, shape, center, normal, confidence, and age;
- target acquisition, rejection, crossing, and retirement events;
- search center yaw, commanded yaw, and search phase;
- boundary type, current allowance, and violation reason;
- PX4 position reset counters and coalesced in-flight relocalization count.

## Commands

Development and tests run from the repository root in WSL:

```bash
source /opt/ros/humble/setup.bash
source /home/lenovo/uav/px4_msgs_ws/install/setup.bash
colcon build --base-paths ros2_ws/src --packages-select \
  racing_perception racing_px4_control racing_bringup --symlink-install
pytest -q ros2_ws/src/racing_perception/test
colcon test --base-paths ros2_ws/src --packages-select \
  racing_px4_control racing_bringup --event-handlers console_direct+
colcon test-result --verbose
```

The eventual four-gate launch interface is expected to remain compatible with:

```bash
ros2 launch racing_bringup gate_alignment.launch.py \
  gate_count:=4 enable_circle_detection:=true \
  max_course_radius_m:=<venue-approved-radius>
```

## Project Structure

- `ros2_ws/src/racing_perception/racing_perception/`: detection, multi-candidate
  tracking, target identities, and target-lock protocol.
- `ros2_ws/src/racing_perception/test/`: pure geometry, association, exclusion,
  and selection tests.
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
if (crossing_confirmed(telemetry, active_gate_)) {
  completed_gate_ids_.insert(active_gate_.id);
  transition(MissionState::GateSearchHold, now_s);
}
```

Use explicit SI-unit suffixes (`_m`, `_m_s`, `_rad`, `_s`) and reject non-finite
inputs at module boundaries.

## Testing Strategy

1. Unit tests first for spatial association, completed-gate exclusion, candidate
   ranking, turn-angle bounds, plane crossing, yaw slew, and dynamic corridors.
2. Mission integration tests for four distinct mixed-shape gates with lateral,
   vertical, and heading offsets; duplicate detections must not increment count.
3. Recorded-bag replay tests using the successful one/two-gate bags before new
   hardware flights; existing successful behavior must remain valid.
4. Simulation or deterministic synthetic replay for four gates, including one
   large turn, transient target loss, and simultaneous candidate visibility.
5. Staged real flights: one gate regression, two gates, three gates, then five
   consecutive four-gate completions with retained bags and no intervention.

## Boundaries

- Always: preserve a global hard geofence, require stable target confirmation,
  record mission decisions, write failing tests before behavior changes, and keep
  each increment buildable.
- Ask first: change venue safety dimensions, camera extrinsics, PX4 estimator
  parameters, or proceed to armed real-flight validation.
- Never: remove estimator/Offboard failsafes, let one detection enlarge the flight
  boundary, count a gate only from elapsed distance, or claim real-flight success
  from unit tests/simulation.

## Success Criteria

1. A deterministic four-gate scenario containing rectangle and circle gates,
   lateral/vertical offsets, and at least one heading change of 60 degrees or more
   completes and lands.
2. Four distinct IDs are retired exactly once; duplicate and previously completed
   detections never increment the completed count.
3. Simultaneously visible gates do not cause target hopping after acquisition.
4. Crossing follows the active gate plane/normal, not the takeoff heading.
5. A stable target may extend only the dynamic local corridor; the vehicle never
   exceeds the configured global radius, altitude, or per-leg limit.
6. Target loss produces bounded search and reacquisition; timeout produces a
   controlled landing with an explicit reason.
7. Existing single-gate and two-gate regression tests and bag replays still pass.
8. Final hardware acceptance is five consecutive four-gate completions with full
   bags, no collision, no operator takeover, no severe VIO reset, and automatic
   terminal shutdown after landing.

## Open Questions Requiring Venue Confirmation

1. Maximum start-to-farthest-gate radius and maximum altitude.
2. Maximum expected turn angle and whether a next gate can be behind the aircraft.
3. Minimum/maximum gate spacing and whether multiple valid gates can be visible at
   the same time.
4. Whether course order is purely spatial or marked by color/number not currently
   available to the depth-only detector.
5. Exact gate shapes/opening sizes and the official rule for proving a crossing.
