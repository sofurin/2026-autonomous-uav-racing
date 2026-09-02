# Fixed-yaw trial after the 22:30 / 22:37 / 22:43 flights

## Recorded evidence

The operator confirmed that all three Offboard exits were deliberate takeovers
after visible deviation. These exits are consequences, not the deviation cause.
All times below use the bag recording offset, not time since liftoff.

| Bag suffix | Before takeover | Recorded selected target |
| --- | --- | --- |
| 223014_917005 | First GateCross; second GateAlign 1.7 s, actual yaw range about 18 degrees | Right-side circle; expected shape empty |
| 223747_694778 | No GateCross; initial GateSearchHold 3.0 s | No valid guidance during that search; commanded yaw constant |
| 224348_727138 | First GateCross; second GateAlign 2.6 s, actual yaw range about 33 degrees; approach 0.2 s, re-align 0.7 s | Right-side circle; intended straight-line frame moved left in image |

Both crossing flights loaded zero local/general yaw search amplitudes and
`gate_search_full_rotation=false`, but `enable_per_gate_heading=true` still
allowed visual-centering yaw in GateAlign. The latest second acquisition began
with about 1.5 m right error and 2.1 m forward distance to its selected target.
At bag t=79.389 s the right-side ring was near the image centre, while the
straight-line frame was displaced to the left. At t=80.675 s a guidance dropout
returned GateApproach to GateAlign; no second GateCross occurred.

Full recorded detection batches from Takeoff through the abort-state timestamp:

| Bag suffix | Batches | Rectangle evaluated | Accepted rectangles | Accepted circles |
| --- | ---: | ---: | ---: | ---: |
| 223014_917005 | 264 | 176 | 0 | 156 |
| 223747_694778 | 143 | 112 | 0 | 20 |
| 224348_727138 | 263 | 161 | 0 | 185 |

These counts alone do NOT prove that a rectangle was classified as a circle.
The operator correctly noted that yaw exposes real rings beside the intended
route; the second-target image/position evidence supports that explanation.
There were visible rectangular frames, yet none in the recorded accepted batch.
Separating prior yaw/viewpoint changes from per-cluster rectangle rejection
still requires fixed-yaw evidence or depth replay. Image visibility alone does
not establish usable depth geometry. The old
mission's empty task sequence does not enforce a prescribed shape/route order.
All 236 recorded rolling-MINCO results during these intervals were shadow-only
and had zero prefix gates; shadow did not command the observed yaw.

Evidence retained in `/home/lenovo/uav/flight_data/20260902_204221/flight_diagnosis_20260902_last3/`.
The derived JSON reports contain 10 Hz latest-message snapshots and original
selected camera frames; full-batch counts above were queried separately without
sampling. Source bags remain unchanged on the NUC.

## Requested bounded change

`hold_takeoff_yaw=true` fixes normal autonomous setpoint yaw to the heading
captured for takeoff, overriding gate-bearing yaw alignment and yaw scanning.
It does not freeze translational or vertical targets, remove alignment/crossing
checks, or bypass operator takeover/landing. Gate-normal geometry remains
available with `enable_per_gate_heading=true` and `enable_gate_normal_path=true`.
Operator-requested controlled landing keeps its existing measured-heading hold.

The flag defaults to false for backward compatibility. The straight-three-gate
trial recipe must explicitly enable it. Existing zero search amplitudes are
retained as well. Disabling only `enable_per_gate_heading` was not selected
because the existing early return also disables gate-normal geometry.

This is a controlled yaw-isolation trial, not a fix for route identity or all
perception failures. A wrong target can still cause a translational command.
It is not a permanent yaw policy for a complete turning/S-shaped race course.
No real-flight success is claimed by unit tests or deployment preparation.

Rollback: retain the previous `control-eef3f8d` overlay and original launch
recipe; do not remove bags or overwrite that baseline. Turning the new flag off
restores the previous autonomous yaw behavior. Review this temporary policy
before enabling turns or handing control to the rolling planner.

## Verification

Three `MissionController.HoldTakeoffYaw*` tests failed against the old behavior
with only the new default-off configuration field added. After the implementation
change, all 121 local controller tests passed, including explicit vertical-search
movement and default-off yaw behavior. The controller library and executable
built successfully. Internal read-only review found no blocking issue.
The XML result is retained beside the derived flight reports. These are offline
tests, not a hardware hover or three-gate flight qualification.
