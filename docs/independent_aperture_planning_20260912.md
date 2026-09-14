# Independent aperture planning — 2026-09-12

The new optional backend selects an aperture point and builds a minimum-jerk trajectory without the legacy controller's centerline or corridor. It retains mission sequencing, RC/VIO checks, flight boundaries and trajectory tracking. No deployment or real-flight validation was performed.

## Behavior and limits

- Explicit `planner_independent_aperture` defaults to false and is mutually exclusive with `planner_controller_aligned_trial`. `planner_aperture_geometry_verified` also defaults to false; it is an external geometry-model admission assertion, not a measurement performed by this software.
- Complete, convex planar geometry and known nonempty error budgets are required. The nominal polygon is further eroded by pose, angular and tracking allowances. Partial/point-only memory can support bounded approach, but cannot authorize independent aperture crossing.
- The backend projects the current motion onto the eroded region and compares that point, an interior blend and centroid over a finite timing grid. This permits off-center selection but is not global time optimization or joint multi-gate optimization. Large yaw changes remain unsupported for moving handoff.
- Exact initial position, velocity and acceleration are preserved. Continuous derivative bounds and per-span Bezier hulls validate the path through a configured gate-plane slab. The enclosing box used for derivative validation is not an observed obstacle-free corridor; arena constraints and approach-space assumptions remain separate.
- Geometric center remains the identity anchor. Plane-clear completion and stopping-tail alignment use the selected route point. First and later gates share the independent crossing backend; rectangle and polygonal-circle inputs are supported.
- Independent ROS guidance uses source timestamps for epoch freshness, so delayed old-gate messages cannot become fresh merely on delivery. Typed shadow shapes are checked at every epoch. Legacy mode retains its existing timestamp behavior.
- The current frame adapter still follows the existing yaw-based optical-to-local convention. This change does not establish calibrated full-attitude aperture geometry or supply missing physical dimensions/error bounds.

## Verification

13 CTest suites / 374 individual tests pass. New coverage includes moving entry, off-center completion, entry outside the aperture projection, reversed polygon winding, rotated geometry, circle geometry, unknown/empty error budgets, stale/wrong-epoch observations, narrowed slab rejection and point-only memory admission.

The isolated localhost ROS test uses synthetic PX4 telemetry, ideal setpoint following, remapped actuator outputs and disabled arming commands. It completes rectangle–rectangle–circle with centers 0.30 m lateral to the aircraft route while keeping lateral setpoints near zero. It deliberately delivers old-gate guidance for 0.12 s after each epoch change. Both subsequent gates adopt moving continuations; exact delays and velocity minima are in the adjacent JSON. An initial three-gate interface run timed out at the third gate, prompting source-time freshness hardening. The final delayed-message case passes. Unknown-region input completes zero gates and reports `aperture_geometry_or_error_budget_unproven`.

Under identical limits, one controlled unit fixture has independent duration 5.631800 s versus legacy-center route 5.662769 s. This small scenario-specific difference is not a measured racing improvement. ROS tests are interface evidence, not camera, vehicle dynamics or real-flight validation.

## Real input and rollout

The previously analyzed flight's 79 complete candidates all have `error_region_checked=true`, `error_region_nonempty=false`, and unknown angular bounds. Center bounds range approximately 0.142–0.216 m. Thus the recorded input cannot enable this backend as it stands. Do not flip admission flags or invent bounds to force it through. Next work is to validate producer opening geometry, frame transforms and uncertainty semantics, then replay the same recordings through admission and planning before a ground deployment check.

Source separation matters: this integration worktree contains older perception code. Production perception is in `/home/lenovo/uav/worktrees/perception-gate-continuity` (f52df6f); do not overwrite it with this worktree's perception package.

DSH review was attempted but the harness reported missing `deepseek-official` credentials. No DSH review result is claimed.
