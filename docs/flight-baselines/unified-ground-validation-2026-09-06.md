# Unified passage: first NUC ground validation

## Scope and flight boundary

The user authorized preparing the test version and ground validation. The user
subsequently clarified that takeoff must wait for an explicit takeoff instruction.
This session sent no arming, mission-start, mode-switch, or flight setpoint commands.
At shutdown the aircraft was freshly confirmed disarmed and landed.

The tested combination was the existing `control-c9b30f3` six-gate controller,
shared perception from `c3acf95146d022e2ea10647940bc3534c2333323`, and the unified
passage shadow. Shadow outputs retained candidate-only/observation-only flags;
there was no shadow controller takeover or online swept-body certification.
The offline four-piece searches were not added to the live controller.

## Isolated deployment and recording

NUC container: `ros2_humble_main`.

* Deployment: `/root/docker_ws/deployments/unified-ground-c3acf95`.
* Ground staging/evidence: `/root/docker_ws/ground_staging/20260906-c3acf95`.
* Standby entry: `runtime/launch_standby.sh` under that deployment.
* Version/configuration fingerprints: `runtime/manifest.json`.
* Original entry remains unchanged:
  `/root/docker_ws/run/launch_six_c9b30f3_perception_969e44b_shadow_e6af3b6b_standby.sh`.
* Closed bag:
  `/root/docker_ws/flight_data/rosbags/2026-09-06/gate_alignment_20260906_235328_810558`.

The host mount is `/home/zjutdeus/docker_ws` for container `/root/docker_ws`.
Source archive SHA256 was
`e9b575b96be992dfe0bd0b3869c2c88e461e2baa128fa75cb3144660fd93f36f`.
Four NUC packages built successfully; colcon reported **702 tests, zero failures**.
The controller binary remained SHA256
`05657051d852c8086a6e1581d261ffeee674a1815e2e990716c0ce799e59c28c`.

The unqualified old environment resolved OpenVINS to the mutable `/uav/install`.
This isolated entry explicitly pins OpenVINS and its libraries to the deployed
`uav_deploy/6edd4f4/stage/install` baseline. The calibration chain SHA256 remains
`01a5e8aa748d568f55586bb2b279ad3796f27e352e1308de3bd98ab9415c8740`.
Live camera serial `819312070652`, firmware `5.12.3`, 848 x 480 at 30 FPS, and
equal depth/infra1 optical transforms were verified.

The full-frame supplemental batch was enabled. The partial profile retained
the previously evaluated nominal opening, outer-frame alternatives, error bounds,
and 0.4 x 0.4 m planar diagnostic footprint; these are assumptions, not measured
free-space bounds or a replacement for the 330 x 330 x 150 mm actual body envelope.

## Observed results and failures

The first 35-second sample contained 671 full products and 1048 partial products.
All 671 common source headers had identical callback counters. The complete
detector produced about 19.17 Hz, with approximately 3–6 ms processing time and
47.5 ms p95 source-to-observer age. Partial assessment was 29.94 Hz with 47.0 ms
p95 age. These are stationary ground measurements, not recognition success
rates or flight waiting times. The 30 Hz wall-clock rate limiter can skip camera
callbacks near its period boundary; the actual full-product rate was below 30 Hz.

The camera was near floor level. The nearest rectangular upper edge was clipped
against the image top; distant rings were visible. There were no accepted gate
poses, valid legacy guidance, or real-scene unified candidate trajectories in
this bag. This run therefore **does not validate positive gate acquisition**.

Two independent faults were observed:

1. At about 60.04 seconds after the first recorded message, OpenVINS messages
   with the same timestamp had conflicting content, including a NaN position
   in the second message. The unified node correctly latched invalid VIO input.
   Another hardware launch was observed during this interval and the user
   confirmed concurrent hardware testing. This temporal association does not
   establish which publisher created each conflicting message. The protection
   must remain; do not filter away invalid VIO to claim a clean replay.
2. From about 85.99 seconds, matching image headers had different producer
   counters. Across the recorded common images the partial-minus-full offsets
   were zero for 1251, minus one for 17, and minus two for 1397. Independent
   callback counters are not a shared image identifier. The old joiner would
   reject these even with valid VIO. The final 8-second probe had 94 common
   headers, all with offset minus two, and only invalid shadow outputs.

The first fault predates the second: it would be incorrect to attribute the
entire real-run failure solely to the frame-counter offset.

Initial RC loss/preflight failure recovered before shutdown; the final snapshot
reported preflight checks passed, disarmed, landed, and no failsafe. That snapshot
does not authorize takeoff or guarantee the next session's readiness.

The bag was closed by the recorder and passed SQLite `quick_check`. It contains
2737 full batches, 4371 partial assessments, 13913 unified outputs, 10410 VIO
messages, 4304 compressed depth images, and 4098/4099 infrared images. Recorded
`vehicle_command`, `trajectory_setpoint`, and `offboard_control_mode` counts were
all zero. The IMU bridge emitted an existing double-shutdown exception on SIGINT;
the recorder nevertheless closed and validated the bag successfully.

## Frame-join correction and verification

The local follow-up fix keys pending products and stream watermarks by the exact
camera timestamp, while checking the fixed camera frame and each producer's own
strictly increasing timestamp/counter. It does not match nearby timestamps,
rewrite either incoming message, or use one producer's counter to age the other.

The partial producer remains the sequence owner for the unified result and
sealed planning event. The full product retains its original counter; its
transform is bound to that counter only after exact camera event equality.
The observation merger validates shared event time and world frame rather than
comparing independent producer counters. Full/partial indices are both logged.
VIO rejection now logs its reason and timestamp; its fail-closed behavior is
unchanged.

Verification:

* A new unit regression failed on the original merger for counters 98 and 100
  belonging to the same image, then passed after the fix.
* Different image timestamps (even one nanosecond apart), wrong camera frames,
  and moved-from event states remain rejected. Producer counters stay intact.
* All 17 planning ROS CTest targets passed after the change.
* `scripts/verify_unified_live_frame_join.py`, on a dedicated localhost-only ROS
  domain, failed on the old installed node and passed on the new built node:
  22 exact-image joins, 18 synthetic candidate outputs, recovery after missing
  products, and no join for the deliberately different image. No authority
  flags were granted.

The frame-join fix is locally built/tested, not yet ground-tested on the NUC.
The NUC `unified-ground-c3acf95` directory is the earlier tested version and must
not be described as containing this fix. Do not resume that version as a passed
flight candidate. Stage/build the corrected version and repeat an exclusive
ground session, including a positive gate observation, before calling it ready.
Only perform takeoff after the user's explicit instruction.
