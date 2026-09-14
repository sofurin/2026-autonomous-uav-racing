# Bounded historical aperture plus current partial selection — 2026-09-13

## Connected behavior

prepare_remembered_aperture combines an original complete PlannerObservation with a newer partial observation of the same track/epoch and nominal budget. It requires a verified independent aperture policy, known full-source direction/position errors, explicit additional temporal errors, and common physical-frame provenance established by the caller. The original source must still satisfy the execution freshness limit (maximum permitted policy age 0.5 s; current policy default 0.2 s). Producer memory may exist longer than execution admission allows.

The current polygon is projected into the old gate plane as a center-point selection restriction. Unknown partial angles do not define or enlarge physical free space. Existing physical/body/error erosion is applied first; the selection restriction is then intersected without charging the body twice. Empty intersections, inconsistent planes, changed budget/identity, unknown bounds and expired data reject. Both fixed-footprint and 3D-body paths use the restriction in whole-slab checks.

The derived observation preserves original complete geometry, original source_time_s, and complete-source provenance; it does not relabel the current image as complete. geometry_valid_until_s records temporal error coverage. The builder rejects trajectories extending beyond that coverage even if the region is currently nonempty, reserving the full allowed adoption window. Changed policies cannot extend the error coverage silently.

OffboardMissionNode consumes FullPassageSource version 2 only for a source-matched current partial candidate. It checks shape/model/budget/world frame, quality, timestamps, same-image assessment binding and source-time physical transforms. On success the existing mission flow receives the original full-source observation with the new restriction and larger error; measured-view lookup also uses the original stamp. Source freshness and full confirmation therefore cannot be refreshed by repeated partials. Preparation failure leaves existing partial-only behavior in place. No autopilot arming logic changes.

## Explicit configuration

The new branch defaults OFF. Live launch/config files were not enabled or edited.

- planner_remembered_aperture_enabled: false by default; requires independent route and verified aperture geometry when enabled.
- planner_remembered_center_error_m, planner_remembered_normal_error_rad, planner_remembered_in_plane_error_rad: default -1 (unknown). These are ADDITIONAL total temporal error bounds at the gate center in the common control frame, not arbitrary fit residuals or rates.
- planner_remembered_error_horizon_s: default -1. Coverage ends at ORIGINAL full source time plus this horizon; partial frames cannot extend it. Enabled configuration must explicitly provide finite valid values; horizon is bounded to 30 s.

Current real rectangle sources still carry unknown in-plane error, actual gate inner dimensions remain unverified, and temporal bounds have not been calibrated. The positive-test values are synthetic assumptions and must not be copied into live configuration as measurements. This connects the implementation but does not make current flight data eligible for independent partial-view crossing.

## Verification

391 control C++ cases pass across 14 suites. New tests cover a noncentral executable path built from a known historical aperture plus unknown-angle partial restriction; preservation of original time; stale/unknown/changed/empty cases; whole-path error coverage; and 3D body clearance with no double erosion of the partial selection polygon.

An isolated localhost ROS test drives the actual offboard_mission binary using synthetic sensor messages and an ideal reference follower. ALL control candidates are partial-only and carry older complete sources, with original timestamps held across several partial updates. It completes three gates and continuous handoffs without an automatic arming command. The negative run sets historical rectangle in-plane error unknown and stays at gate_search_hold with zero gates and no gate_cross state. Exact metrics are saved in the adjacent JSON. These are synthetic integration results, not hardware or faithful flight replay results.

Source: test/verify_remembered_handoff_ros.py; use ROS_LOCALHOST_ONLY=1, ROS_DOMAIN_ID=199, RACING_HANDOFF_INDEPENDENT_APERTURE=1, RACING_HANDOFF_BODY_ENVELOPE=1 and RACING_HANDOFF_REMEMBERED_APERTURE=1. Set RACING_HANDOFF_REMEMBERED_UNKNOWN=1 for the negative case. The harness supplies explicit synthetic geometry/error assumptions and never permits an automatic arm command. Build/log evidence: /tmp/remembered-control-final.log, /tmp/remembered-node-final.log and /tmp/remembered-aperture-*-ros-final.log.

## Next work

Validate real inner dimensions and rectangle direction uncertainty, then calibrate the temporal error horizon in the shared VIO/PX4 physical frame. The recorded whole-curve audit shows only small gains from target restoration and high acceleration in the stopping tail. Optimize time allocation and continuation together; synthetic three-gate PVA continuity does not prove lap-time improvement. The current controller still adopts one current gate observation at a time and regenerates checked per-gate trajectories; it does not execute a whole multi-gate shadow spline directly. No NUC deployment, startup or real flight was performed.
