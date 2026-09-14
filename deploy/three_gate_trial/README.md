# Controller-aligned three-gate experiment

By default, the original controller admits GateCross using its existing guidance, alignment,
normal, freshness and VIO checks. In this explicitly selected experiment MINCO
executes the crossing, ending at the original admitted post-gate target. It stops
after three gates and follows the existing terminal descent. Missing/rejected
planner observations hold alignment; they never silently execute a legacy cross.

The optional `planner_continuous_handoff` mode joins subsequent gates from the
executing reference while a stopping tail remains available. Its behavior,
candidate parameters and validation limits are documented in
[CONTINUOUS_HANDOFF.md](CONTINUOUS_HANDOFF.md). Initial takeoff/first-gate alignment
still uses the existing controller. This is conditional gate-to-gate continuity,
not a continuously retargeted global six-gate plan.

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

Default reference limits: speed 0.65 m/s, duration <= 12 s. Spline acceleration is limited
to 0.40 m/s², reserving capacity for changes of the execution clock within the
0.60 m/s² nominal reference acceleration limit. Execution sends position,
velocity and acceleration feedforward at 50 Hz. This follows the
[PX4 position-mode feedforward contract](https://docs.px4.io/v1.16/en/flight_modes/offboard).

The default hard tracking allowance is 0.08 m. Tracking slowdown begins at 0.03 m
and requests zero clock speed at 0.06 m. Scale ramps integrate exactly, including
the constant-speed remainder of a command interval. Feedforward uses
`v = p' * scale` and `a = p'' * scale² + p' * scale_rate`.
The scale-rate bound uses the certified speed/acceleration bounds of this spline.
VIO emergency hold freezes the reference and sends zero velocity/acceleration;
its physical braking transient is handled by PX4 and is not covered by the
nominal spline/clock acceleration bound. Recovery ramps from zero clock speed.
Tracking/clock faults follow existing landing. These are reference constraints
and software tests, not measured flight limits.

Validation: original controller regressions; wrong epoch/staleness/normal/target
rejections; frame yaw/origin and timing/reset checks; spline PVA/yaw preservation;
three gates with camera dropout and 0.4 s simulated inner velocity-loop response; actual
first-three-gate admission fixtures from the successful 20260907_215736 flight.
Recorded target differences are 0.0103/0.0440/0.0220 m. Duration search now refines
the first feasible bracket without loosening any witness requirements. These
replay fixtures do not establish real-flight success or global time optimality.

The 20260907_232422 first-gate failure exposed a position-only execution defect:
an 8 cm lead budget limited practical forward speed to approximately 0.075 m/s.
A regression model for the b13a31b feedforward change, with position gain 0.9/s and 0.2 s inner velocity response,
reproduces the old crawl (only 0.607 m after about 9 s). The corrected executor
completes the synthetic crossing in 5.78 s. With a 0.25 m/s² transverse
disturbance lasting 2 s, it finishes in 6.54 s with maximum tracking error
0.0490 m. These are model results, not a replay of the physical aircraft under
new commands, and are not SITL or flight validation.

The launch files are copies of the successful VIO-time-fix deployment with only
the new trial parameters forwarded and planner state topics added to recording.

The optional `enable_planner_gate_sequence` mode now supports explicitly ordered rectangle/circle sequences. See [generic sequence behavior and limits](../../docs/generic_gate_sequence_20260909.md). It does not enable the legacy 3+3 U-turn mode or automatically deploy/arm.
