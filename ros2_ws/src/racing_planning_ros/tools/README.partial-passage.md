# Partial-passage world continuity probe

`partial_passage_shadow_node` consumes the independent partial-passage
assessment and OpenVINS odometry. It is disabled unless `shadow_enabled=true`,
has no flight launch entry, and publishes only `PartialPassageShadow` on
`/perception/gates/partial_passage_shadow` by default. It never changes the
existing `GateTrackManager`, `GateDetection`, MINCO selection or PX4 commands.

The input camera event is sealed using the existing `OpenVinsEventStateParser`:
the exact image timestamp and frame index must match a valid same-time
transform, interpolated from bounding odometry samples where necessary. There
is no latest-pose lookup or extrapolation fallback. The new producer needs the
same explicit `openvins.*` extrinsic, time-offset, interpolation-gap and
transform-uncertainty parameters as the existing shadow parser. See the
verification script for parameter names; its identity calibration and static
VIO are synthetic fixtures, not NUC calibration.

The continuity check is deliberately separate from the complete-gate tracker:

- At least three valid inputs spanning at least 0.15 s are required; source
  gaps above 0.3 s restart the count. Source and steady receive age limits are
  0.5 s, further limited by the assessment's source-age limit.
- After confirmation, a fresh, ordered `NO_REGION` with fully cleared geometry
  and unchanged assumptions may retain support internally. It immediately
  publishes an empty result with count zero, including to late subscribers.
  Recovery requires new valid geometry, its exact-time VIO transform and the
  original anchor checks. Source gap and both age limits are measured from the
  last valid geometry, never from an empty message. Unconfirmed evidence cannot
  accumulate across absence. `consecutive_samples` counts valid support samples
  and may span this bounded gap only after confirmation.
- Geometry is compared in the world frame with the first accepted anchor,
  never with a moving average. A centre shift above 0.3 m or orientation change
  above 0.2 rad latches `IDENTITY_CHANGED`. These are diagnostic association
  thresholds, not calibrated physical error bounds or permanent identity proof.
- Rectangle orientation comparison treats reversing both in-plane axes as an
  equivalent basis (a half-turn about its signed normal). This prevents an
  eigenvector sign change from appearing to be a new gate. Normal reversal,
  90-degree width/height exchanges, genuine rotation and center displacement
  still face the original limits. The published geometry retains the current
  observation's representation; its width-axis sign is not a flight heading.
- Profile/size/error changes also latch identity change. Invalid/ambiguous
  inputs, expiry and missing odometry clear the public geometry; they do not
  silently erase the anchor. A genuinely new mission epoch or re-entry into
  `takeoff` resets it. Repeating an epoch does not reset it.
- Every accepted geometry input must have a finite convex polygon, coplanar target
  inside it, and dimensions/region consistent with its declared footprint and
  margins. This checks message self-consistency, not the truth of dimensions.
- The node retains at most one pending image assessment and waits at most
  0.5 s of steady time for odometry. The existing parser has a bounded 128-sample
  buffer. Source order survives mission resets; a restarted image producer or
  backwards ROS clock requires restarting this shadow session as well.

Only `CONSISTENT` carries geometry. Other results have empty polygons and zero
pose/target fields. Consumers must independently check age if the producer
stops. Correlate the original assessment by source image time/index to recover
the exact size/error assumptions. A transformed polygon is not inflated by VIO
uncertainty and does not certify world-frame clearance. `assessment_only` is
always true and `path_clearance_checked` is always false: there is no swept-body
trajectory, gate-thickness or unseen-obstacle check in this node.

## Reproduce the local ROS check

After building the current `racing_interfaces`, `racing_planning` and
`racing_planning_ros` and the preceding perception executable:

```sh
source /tmp/passage-shadow-install/setup.bash
ROS_DOMAIN_ID=182 ROS_LOCALHOST_ONLY=1 /usr/bin/python3 -s tools/verify_partial_passage_shadow.py \
  /tmp/passage-runtime-install/racing_perception_cpp/lib/racing_perception_cpp/partial_passage_assessment \
  /tmp/passage-shadow-install/racing_planning_ros/lib/racing_planning_ros/partial_passage_shadow_node \
  /tmp/first_frames_full_20260905/frame_00296.436.depth.bin /tmp/passage-shadow-evidence
```

The script repeats one recorded partial-gate image under a static synthetic VIO
scene. It verifies both ROS producers, transformed target preservation, waiting
and expiry, short-dropout recovery with empty late-subscriber output, repeated
absence expiry, equivalent rectangle axes, epoch reset and assumption-change
latching. It is not a replay of
the flight's actual trajectory and does not measure recognition accuracy or
crossing speed. The C++ regression separately exercises moving cameras and a
stationary world gate through real parser-sealed events.
