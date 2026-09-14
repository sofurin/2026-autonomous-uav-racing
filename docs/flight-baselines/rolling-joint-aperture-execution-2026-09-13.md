# Rolling joint aperture execution — 2026-09-13

## Intended behavior

Plan from the currently available reliable prefix (one to three gates), start
without waiting for three visible gates, and extend the moving trajectory when
additional gate information arrives. Current partial observations may constrain
an independently preserved full aperture, including same-image fusion.

This implementation is local and opt-in. It has not been deployed to the NUC or
flown. None of the synthetic dimensions or error bounds below are calibration.

## Data and execution

UnifiedPassageShadow.spline_version == 1 carries the exact translation and yaw
control nets, with breaks derived from piece_durations_s. Receiver reconstruction
must match the representation profile and trajectory SHA-256 before any use.
Both interface overlays and their dependent packages must be rebuilt together;
this is a ROS message schema change.

The receiver binds gate geometry to source-time physical PX4 coordinates, checks
the ordered identities and actual task shapes, and checks every gate slab and
the complete spline dynamics. The mission checks its flight boundary and start
seam again at adoption. A directly admissible producer spline is used unchanged
(apart from exact knot refinement). If its timing or selected knots do not fit
the admitted geometry, the adapter solves one joint spline from the same start
P/V/A and gate route. It does not build separate stopping paths for each gate.

A moving update samples the active spline 80 ms ahead and solves a replacement
from that P/V/A/yaw state. Admission requires the same active generation, source
freshness, known remaining gate identities, and matching derivatives. The
command interval is split at the seam, so a jittered timer need not land exactly
on it. A late or inconsistent replacement is discarded while the previous
checked path continues. Full-speed tracking is required for this splice.

Crossing an interior gate advances the gate index without resetting the spline
clock or entering acquisition. If the known prefix ends before the mission,
the aircraft follows its stopping tail while the next gate may arrive; a timely
replacement uses the same moving splice. With no usable update, it reaches the
checked stopped endpoint and waits.

## Partial observation ownership

- Original full-source geometry and timestamp remain unchanged.
- Additional configured temporal errors are added to original center/angle
  bounds; the current partial polygon only restricts the selection region.
- Version 2 requires an older full image; version 1 fusion requires the exact
  same image. Sources from the same image are not independent confirmations.
- Original bounds must cover the entire remaining execution. Runtime expiry
  and localization-frame invalidation stop execution through the existing
  failure path. Unknown direction bounds do not become zero.

## Tests and evidence

Native tests cover exact curve preservation, positive interior crossing speeds,
all-path rejection, unknown/expired geometry, changed identities, later mission
epochs, same-image versus historical ownership, moving P/V/A splices, jittered
control intervals, and localization-frame invalidation.

Isolated ROS tests use domain 198, localhost only, an ideal reference follower,
and remapped /joint_test/* command outputs:

| Scenario | Result |
| --- | --- |
| Initially 1 gate, then 2, then 3; every current candidate partial-only | 3 gates, no acquisition stop; intermediate clearance speeds about 1.376 and 1.454 m/s |
| Next two gates supplied only after gate 1 clears | 3 gates; moving tail replaced before stopping; intermediate speeds about 1.017 and 1.011 m/s |
| Same-image full/partial fusion | 3 gates; intermediate speeds about 1.381 and 1.452 m/s |
| Modified spline controls with unchanged hash | 0 gates; waits with content mismatch |
| Unknown historical full-source in-plane error | 0 gates; waits without an admitted aperture |

No test observes an automatic arm command. These are control-node ROS tests with
synthetic perception messages, not real-camera recognition, simulated vehicle
dynamics, real flight, or a speed comparison with the old controller.

Reproducible tests:

- test/test_joint_aperture_execution.cpp
- test/dump_joint_trajectory_fixture.cpp
- test/verify_joint_execution_ros.py
- Producer test_unified_passage_minco: exact message reconstruction and hash
  equality for one, two, and three gates.

Compact ROS results are in the accompanying JSON. Temporary detailed traces
remain under /tmp/joint-execution*-ros/.

## Configuration and remaining limits

The node parameter planner_joint_execution defaults to false. It requires the
existing independent verified-aperture route, explicit remembered-aperture
temporal bounds, gate-search mission, and disabled optional cross-track velocity
feedback. Normal PX4 tracking, VIO/health checks and operator mode handling remain.
The new parameters are node parameters; the legacy bringup launch does not yet
forward the independent-aperture parameter group.

The horizon is at most three gates, not a requirement to see three gates. Gate
sequence mode retains the full mission count while each update has this bounded
horizon. A replacement preserves already admitted remaining gate identities;
it does not silently drop known future gates. Updates within a gate slab may
fail the whole-path admission and defer to the existing checked path.

Current joint trajectories have fixed yaw. Large turns, including the 3+3 row
turn, retain their separate maneuver and are not demonstrated by the joint ROS
test. Startup admission is from hover; moving replacement is tested after a
joint path is active. It is not a full takeoff-to-course optimizer.

Actual opening dimensions, rectangle orientation bounds, body-origin residuals,
and temporal error coverage remain to be established. Existing real rectangle
in-plane uncertainty is unknown; this change does not enable that geometry by
inventing a bound. A never-seen complete aperture is not established by a lone
unconstrained fragment.
