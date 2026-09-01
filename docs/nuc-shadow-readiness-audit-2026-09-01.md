# NUC shadow-planner readiness audit — 2026-09-01

This is a read-only audit of the latest known flown runtime and bag. It records
evidence, not a claim that the new planner has flown.

## Runtime inspected

- Host: `nuc-13`
- Worktree: `/home/zjutdeus/docker_ws/candidate_worktrees/post-gate-continuity`
- Branch: `codex/post-gate-continuity`
- Commit: `123c97b2ed1eeea3e897f272251dac07c77b2581`
- Tracked state at audit time: clean

That deployed revision has no `racing_interfaces`, `GateDetectionArray`, or
`/perception/gates/detections`. The current multi-gate planning core and the
camera-to-world adapter therefore did not participate in this flight.

## Latest flight bag inspected

- Path:
  `/home/zjutdeus/docker_ws/flight_data/rosbags/2026-08-31/gate_alignment_20260831_130722_207882`
- Storage: SQLite3, one 3,557,289,984-byte DB3 file
- Duration: 310.368553702 seconds
- Messages: 229,844 across 40 topics; SQLite counts match metadata

Relevant counts include 9,230 compressed depth frames and matching depth
`CameraInfo`, 19,028 OpenVINS odometry messages, 3,879 OpenVINS poses, and
1,257 legacy gate pose/normal pairs. The 9,230 depth headers and every legacy
gate pose/normal header use `camera_depth_optical_frame`; every legacy output
stamp is a member of the recorded depth-stamp set.

The bag does **not** contain raw depth, `GateDetectionArray`, `/tf`,
`/tf_static`, or `/clock`. Its `16UC1; compressedDepth` payloads contain the
compressed-depth header followed by PNG data and can be decoded losslessly,
but they cannot be played directly into the detector's raw
`sensor_msgs/Image` subscription.

## Transform evidence

The inspected runtime does not expose one verified event-time chain from the
OpenVINS world frame to the detector frame:

```text
global -> imu -> cam0/cam1

base_link -> camera_link -> camera_depth_optical_frame
```

OpenVINS odometry messages carry `global -> imu` at measurement time. Its TF
broadcaster uses node time and names `cam0/cam1`, so those TF messages are not a
strict substitute for a detection-time `global -> camera_depth_optical_frame`
transform. `odom_bridge` publishes PX4 visual odometry rather than TF. The URDF
base/camera transform is documented as a CAD value, and the bag omitted the
RealSense static optical transforms. No `imu -> base_link` bridge was found.

Consequently, the old bag cannot prove a camera-to-world transform by TF replay.
A replay may construct one only from event-time OpenVINS odometry plus one
frozen, independently calibrated `imu -> camera_depth_optical_frame` extrinsic
and nonzero interpolation, VIO, timing, and extrinsic uncertainty bounds.

## Safe next sequence

1. Deploy the current typed `GateDetectionArray` producer. It must copy the raw
   depth header exactly and use a monotonic source-frame index.
2. Freeze `global` as the first shadow world-frame name. Do not relabel it as
   `world`, `map`, or `odom`.
3. Calibrate and version exactly one complete IMU-to-depth-optical extrinsic;
   do not combine OpenVINS `cam0` and the URDF/RealSense tree by name guessing.
4. Build a deterministic compressed-depth replay path that preserves original
   stamps and frames. Bypass or control the detector's steady-clock rate gate.
5. Replay only depth, `CameraInfo`, event-time VIO, and mission-selector inputs
   in an isolated ROS domain. The bag contains recorded `/fmu/in/*` topics;
   whole-bag playback is forbidden for shadow validation.
6. Reject every candidate batch lacking an exact event-time transform or the
   audited nonzero uncertainty profile. Never fall back to latest or identity.
7. Record `GateDetectionArray`, adapter rejections, shadow selection, event-time
   transform inputs, `/tf`, `/tf_static`, source commit/config/extrinsic IDs,
   and recorder integrity in the next ground or flight bag.
8. Validate offline first, then live with propellers removed and no arming. The
   shadow package must have no `/fmu/in/*` publisher dependency.

Only after this evidence chain is closed should the shadow node feed the sealed
tracker and selector. Crossing, passage, trajectory, and vehicle authority
remain separate later gates.
