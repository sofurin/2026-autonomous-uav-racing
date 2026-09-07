# Association of partial frame observations

`FrameBoundaryTracker` is a geometry/continuity core. It neither
publishes ROS messages nor participates in flight control. Its local hypothesis
ID is an association hypothesis, not proof of physical gate identity or passage
authority. Static gate structure is assumed.

The subsequent [diagnostic ROS adapter](frame_boundary_diagnostic.md) uses this
core with event-time sensor ingress. It remains separate from flight control.

## Inputs and association

Each batch has an explicit target epoch, world epoch, camera/world frame names,
calibration ID, image source timestamp, pose event timestamp, current source-clock
time and current steady-clock time. Timestamps are integer nanoseconds. A packed
`ros_event_time_token` is not nanoseconds and must not be passed as a timestamp.
The calling adapter must use the existing sealed OpenVINS event parser to obtain
the exact image-time camera pose. Latest-TF lookups are not interchangeable.

`make_boundary_track_candidate` rotates/translates the measured plane and up to
128 evenly distributed point samples into world coordinates. The point-cloud
mean remains a visible-patch mean, never an aperture centre. Explicit positive
measurement and transform error assumptions are required. Position inflation
includes translation error, range-dependent angular error, measurement error,
and the observed plane RMS; normal inflation includes both angular error terms.
The core validates at most 32 candidates and 128 samples per candidate.

Association compares plane separation, sign-invariant normal angle, and mutual
point-support overlap with a **frozen initial anchor**. It includes both
observations' error bounds. It does not update the anchor to follow incremental
drift or average/merge camera-relative side masks across frames. A different
visible patch can associate when an extended measured structure remains shared.
Nearby coplanar structures with indistinguishable overlapping support remain an
unresolved physical-identity limitation.

The default 0.12 m plane / 0.15 m support limits are conservative starting
limits, not calibrated operating parameters. In recorded data the combined
two-observation uncertainty exceeds that support limit, so the defaults produce
no confirmed associations. An explicit 0.35 m plane/support budget was evaluated
offline; it is not an approved flight setting.

## Output and loss handling

- Only `Observed` returns `current_index`, referring to this accepted batch.
  Confirmation requires three distinct source frames spanning at least 20 ms.
- `Tentative`, `Missing`, `Unmatched`, `Ambiguous`, `Rejected`, and `Expired`
  return no current geometry. Callers must not substitute held geometry or infer
  movement from these statuses.
- An empty frame or unmatched/invalid current geometry breaks the consecutive
  confirmation window. A matching return inside the timeout keeps the hypothesis
  ID but must reconfirm.
- Neither empty frames nor duplicate/out-of-order events refresh the last-match
  clocks. Either source-clock or steady-clock age exceeding 0.5 s clears the
  anchor. `poll` never republishes past geometry.
- Multiple matching candidates revoke the anchor immediately. With no anchor,
  multiple candidates cannot initialize a target by input order. A unique match
  to an existing anchor can coexist with an unrelated rear candidate.
- `reset` clears association on target, world-origin or calibration changes and
  preserves source ordering/boundaries. A clock-origin restart requires a new
  instance; IDs are local to that instance. A watchdog or new-frame monotonic
  clock rollback revokes the anchor.

## Verification, 2026-09-07

Twenty-one new tests cover confirmation timing, exact event pairing, moving
camera transforms, visible-centroid shifts, frozen-anchor drift, rear/side
structures, ambiguity, target/world/calibration reset, missing frames, duplicate
packets, uncertainty, and clock rollback. The complete geometry suite passes
224 tests. Ten positive behavior tests failed with the initial empty core.

The offline replay uses original recorded depth, exact image timestamps,
OpenVINS poses and target epoch messages. It calls the existing sealed event
parser with the captured deployment calibration. All 1131 image events receive
accepted interpolated poses. The older recordings are compared under that same
calibration; their own original calibration provenance is not established here.

With explicit 0.35 m association limits and stated measurement assumptions
(0.02 m / 0.04 rad), confirmed current frames are 79/159 old-success, 84/270
old-failure, 228/419 bounded-search and 178/283 latest. Latest raw structure
observations are 200/283; the previous 1.67 s visibility gap remains. Replays
create new local hypotheses after long gaps, not continuous physical identity.
The script asserts that every unconfirmed/absent/rejected result has zero output
side/contact masks. This is offline evidence, not closed-loop validation.

Evidence and reproducible replay sources are in the main workspace's
`analysis_outputs/version_audit_20260907/`: `boundary_event_poses.json`, captured
calibration YAML, `replay_boundary_tracking.cpp`, its input preparation/runner,
per-frame CSVs, summary JSON, timeline PNG, and test XML/log. No hardware
deployment or flight parameter change was performed. This core-only verification
predated the separately documented diagnostic ROS adapter and its local replay.
