# Remembered handoff detector wiring correction (2026-09-08)

The deployed `febef68` controller subscribed to
`/perception/square_gate/detections`, but the detector publishes
`/perception/gates/detections`. The launch files did not remap these names.
The remembered-handoff flag was enabled, but its detection callback received
no observations. The previous synthetic ROS test published on the same wrong
topic and therefore missed the integration fault.

The controller now consumes the production detector topic. The ROS test
independently publishes on that topic and asserts a moving first-to-second-gate
handoff, with no intervening alignment/search state. Flight parameters are
unchanged; this correction does not enable automatic arming.

## Verification

- Before correction, the production-topic test failed: one gate completed,
  no remembered handoff, and the stopping tail finished.
- After correction, the same ROS process test completed two gates. The
  clear-to-handoff interval was 0.0396 s; minimum reference speed in the handoff
  window was 0.6231 m/s. Maximum adjacent position/velocity changes were
  0.01351 m and 0.00713 m/s. Future-gate observations stop once preparation
  begins, exercising the remembered-observation path.
- All 259 existing C++ tests passed (seven CTest targets).
- These are isolated localhost tests with an ideal reference follower, not
  a successful hardware flight. PX4 command topics are remapped and no arm
  command was observed.

Local evidence: `analysis_outputs/topic_fix_20260908/{red,green}/`.

## Recorded observation audit

The four recent bags were also checked with the production forward-gate
tracker. Camera observations use their source timestamp plus the deployed
0.031627 s offset and only local poses already received at that observation's
receipt time. Frames without a valid interpolation bracket are excluded.
The first-gate reference is reconstructed from recorded target memory and
guidance; this is an observation/geometry audit, not a full controller replay
or a prediction of the modified vehicle motion.

| Recording | Eligible second-gate observations | Confirmed before first completion |
| --- | ---: | --- |
| 19:35:04 | 5 | Yes, 0.272 s before |
| 19:49:02 | 0 | No |
| 19:58:38 | 7 | Yes, 0.384 s before |
| 20:03:13 | 1 | No |

The two confirmed geometries admit the existing two-gate preview. That
geometry calculation assumes both gates are known before departure; its
duration must not be described as a realized moving-handoff flight time.
The other recordings do not establish the four-observation/0.4 s confirmation
required by the existing tracker. Wiring correction alone cannot guarantee
continuous handoff on every recording. One partial or isolated observation
must not be described as a confirmed next gate.

## Teammate configuration reference

Read from the NUC's current `uav/src/uav_controller/launch/offboard_mission.launch.py`
and `uav/src/uav_planner/src/planner_node.cpp`:

| Parameter | Value |
| --- | ---: |
| Crossing / horizontal maximum speed | 0.80 m/s |
| Vertical maximum speed | 0.45 m/s |
| Horizontal maximum acceleration | 1.20 m/s² |
| Vertical maximum acceleration | 0.80 m/s² |
| Horizontal maximum jerk | 2.50 m/s³ |
| Vertical maximum jerk | 1.50 m/s³ |
| Velocity response time constant | 0.30 s |

The 20:11 and 00:21 bags do not provide a complete planner parameter snapshot;
these values describe the current source/launch configuration, not verified
historical effective parameters. The teammate separates horizontal and
vertical limits; our current planner bounds vector norms and reserves part
of its capacity for feedback. The values are not interchangeable parameter
names. No speed/acceleration change is included in this wiring correction.
