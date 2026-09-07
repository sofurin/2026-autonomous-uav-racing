# Frame boundary diagnostic channel

`racing_planning_ros/frame_boundary_diagnostic` connects the shared boundary
observation and association core to real ROS sensor ingress. It publishes only
`/perception/gates/frame_boundary_diagnostic` plus standard ROS log/parameter
events. It has no flight-control publisher. The existing mission controller,
full-gate detector and passage planner do not consume this channel yet.

## Meaning of the result

The `racing_interfaces/msg/FrameBoundaryDiagnostic` message describes current
supported boundary coverage, not the aperture centre, free space, a velocity,
or permission to cross. All masks and the view requirement are cleared unless
the status is `OBSERVED`. Confirmation needs three associated source frames
spanning at least 20 ms, using the frozen-anchor tracker.

| View requirement | Current evidence |
| --- | --- |
| `UNAVAILABLE` | No confirmed current observation |
| `COMPLETE_BOUNDARY` | All four boundary sides supported |
| `HORIZONTAL` | Left or right support unknown; both beams supported |
| `VERTICAL` | Top or bottom support unknown; both side posts supported |
| `BOTH` | At least one side post and one beam remain unknown |

These are optical-image coverage axes. Missing left support does not establish
that the gate is clipped by the left image edge, or that flying left is safe.
`image_contact_mask` is measured independently. Recovery direction needs further
geometry, visibility and free-space checks. No recovery motion is implemented.

`header.stamp` is publication time; `source_stamp` is the image event, and
`pose_stamp` is that exact image event after sealed OpenVINS interpolation.
Pose time is zero outside `OBSERVED`. `source_frame_index` numbers admitted
images within this process; it is zero for unadmitted rejected inputs and events
without an image. A rejected malformed source timestamp is retained as raw
diagnostic data; consumers must check status before converting it to ROS time.

The full diagnostic scope is `source_instance`, `scope_generation`,
`target_epoch`, `world_epoch`, frame names and `calibration_id`. `hypothesis_id`
is local association identity, not a certified physical gate identity. Consumers
must reject unknown/changed scope, old source timestamps and old publication
timestamps. The output uses reliable transient-local depth 1; a late subscriber
can receive a cached message, so receiving it does not establish freshness.

## Ingress and resets

Inputs are rectified raw 16-bit depth and camera info, `/ov_msckf/odomimu`,
`/offboard_mission/target_epoch`, `/offboard_mission/expected_gate_shape`,
`/offboard_mission/state` and `/uav/vio_sanity_ok`. Rectangle aliases are
`rectangle` and `obs1`. Other shapes clear the result. Fixed frames are
`camera_depth_optical_frame`, `global` and OpenVINS child `imu`.

The existing `OpenVinsEventStateParser` supplies the camera pose at the exact
image timestamp, including the configured camera-to-IMU time offset and
extrinsic. Latest-TF lookup and extrapolation are not used. A waiting image can
be retried when its pose bracket arrives. Only the newest pending image is kept;
an `AWAITING_POSE` event may be superseded without a terminal result for that
image. Source and steady-clock expiry are both 0.5 s.

Target changes, entry into takeoff, expected-shape changes and camera intrinsic
changes clear the association and increase scope generation. Earlier image
sources are rejected after a reset. Malformed image payloads clear the scope.
Camera-info validation failure clears the scope and requires valid camera info
again. Duplicate, out-of-order, stale, future, wrong-frame or malformed image
timestamps cannot refresh the association.

VIO must first report valid. Subsequent VIO failure, invalid odometry, clock
rollback, and compromised event interpolation latch `INVALID_INPUT` until
restart. A restart requires a new `source_instance`; a changed VIO world origin
also requires a new `world_epoch`. These values are externally assigned, not
automatically proven unique by the node.

## Configuration and reproducible local verification

The node defaults to `enabled=false`. Enabling requires positive instance/world
IDs, explicit association plane/support limits, measurement position/normal
uncertainty, and the complete existing `openvins.*` calibration configuration.
Configuration is fixed at startup; dynamic parameter changes are rejected.
No operational launch file or flight defaults are changed.

Build the `racing_interfaces`, `racing_perception_cpp` and `racing_planning_ros`
packages with their dependencies in an isolated build/install prefix. After
sourcing ROS and that installation, the integration test can run as:

```bash
ROS_DOMAIN_ID=186 ROS_LOCALHOST_ONLY=1 python3 \
  ros2_ws/src/racing_planning_ros/test/frame_boundary_diagnostic_runtime.py \
  --executable /absolute/build/racing_planning_ros/frame_boundary_diagnostic \
  --output /absolute/test-output
```

It is also registered as CTest `test_frame_boundary_diagnostic_runtime`, with
localhost-only domain 186, serial execution and a 40-second timeout. Do not run
another replay in that same domain concurrently. The test creates and terminates
its own diagnostic process and publishes synthetic sensor/mission-state events.
It checks the complete publisher graph against the diagnostic/log/parameter
allowlist, rather than merely checking one control topic name.

On 2026-09-07, all 231 perception geometry/association/view tests passed. The
actual DDS integration passed complete, missing-side, missing-beam and corner
fixtures, exact pose/source timestamps, delayed pose arrival, malformed source
timestamps, duplicate rejection, target reset, absence, expiry, unsupported shape
and latched VIO failure. Non-observed messages had zero masks and no view advice.

The latest recorded second-gate sequence was also replayed through this actual
node, retaining original source/receipt timestamps with `/clock`. It produced
176 confirmed observations from 283 images: 28 `HORIZONTAL`, 26 `VERTICAL`,
122 `BOTH`, and zero complete boundaries. There were no invalid-input faults.
The earlier per-frame offline core produced 178 confirmations. Frames 113 and
241 were superseded while waiting for the upper pose bracket: the next image
arrived respectively 0.825 ms and 1.873 ms before that bracket was received.

This replay uses explicit experimental association limits of 0.35 m and
measurement uncertainty assumptions of 0.02 m / 0.04 rad, with captured
calibration. VIO-OK is synthetic and exported pose velocities are zero; the
diagnostic computation does not use velocity. This is local recorded-data and
runtime integration evidence, not a flight test or calibrated operating limit.

Evidence is in the main workspace's `analysis_outputs/version_audit_20260907/`:
`frame_view_tests.xml`, `boundary_diagnostic_runtime/summary.json`,
`boundary_diagnostic_recorded_rc_latest/diagnostics.csv`, its summary/config,
and `replay_boundary_diagnostic_node.py`. No aircraft software was deployed.

The subsequent [recovery viewpoint preview](frame_recovery_preview.md) consumes
captured full messages with exact measured geometry. A later DDS run produced
177 confirmations; that run has its own copied input evidence. The 176 count
above records the initial run, not a guarantee of identical callback scheduling.
