# Controller-aligned three-gate experiment

The original controller admits GateCross using its existing guidance, alignment,
normal, freshness and VIO checks. In this explicitly selected experiment MINCO
executes the crossing, ending at the original admitted post-gate target. It stops
after three gates and follows the existing terminal descent. Missing/rejected
planner observations hold alignment; they never silently execute a legacy cross.

`enable_planner_three_gate=true` and `planner_controller_aligned_trial=true` are
both required. Automatic arming is forbidden. The shadow remains candidate-only
and its physical-clearance/authorization flags are not changed. This experiment
does not certify unknown-size openings. The independent aperture-observation
research is not included in the flight overlay.

The adapter reconstructs the source optical observation using time-bracketed
OpenVINS poses and the deployed camera extrinsics, then applies the legacy
controller's optical right/down/forward convention using time-bracketed PX4 local
position and heading. It does not assume that the fused PX4 frame is a fixed
ENU-to-NED swap. Bracket gaps over 60 ms, missing brackets and estimator resets
invalidate the transform. The camera-to-IMU offset is 31.627365 ms.

Admission requires a target difference <= 0.10 m and normal disagreement <= 0.20
rad. The trajectory control hull stays within the controller crossing tube, which
covers the original head/center/terminal projections plus 0.04 m transversely.
This is a deviation constraint, not a free-space certificate. The original
continuous certifier checks the refined spline's enclosing axis box and dynamics;
the oblique tube is checked separately against every translation control point.
Knot insertion tightens the bounds without changing the intended spline.

Reference limits: speed 0.65 m/s, acceleration 0.60 m/s², duration <= 12 s. Execution
uses position-only setpoints at 50 Hz with a 0.08 m lead/tracking allowance. VIO
hold stops reference progress; tracking/clock faults follow existing landing.
These are reference constraints and software tests, not measured flight limits.

Validation: original controller regressions; wrong epoch/staleness/normal/target
rejections; frame yaw/origin and timing/reset checks; spline PVA/yaw preservation;
three gates with camera dropout and 0.4 s simulated position-response lag; actual
first-three-gate admission fixtures from the successful 20260907_215736 flight.
Recorded target differences are 0.0103/0.0440/0.0220 m and nominal planned durations
5.8977/4.8852/5.5625 s. These replay fixtures do not establish real-flight success.

The launch files are copies of the successful VIO-time-fix deployment with only
the new trial parameters forwarded and planner state topics added to recording.
