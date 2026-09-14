# Cross-track execution feedback experiment

The 16:28 run of 6ced054 aborted at 16.2 cm reference error before gate 1. The
trajectory clock slowed every component while transverse error kept growing.
This change adds `planner_cross_track_feedback:=true`, default **false**, to
controller-aligned three-gate trials. It is not enabled in the deployed release.

## Behavior and scope

The frozen nominal spline and its full 3-D hard tracking allowance are retained.
Neither the gate center nor the reference position is moved to conceal error.
Before gate completion or replacement, the old nominal reference is still checked.

Feedback projects reference-minus-reported-position onto the plane perpendicular
to the admitted gate direction. A 2/s position gain requests additional correction
velocity, bounded and ramped independently of the trajectory clock. Its rate is
also included in the acceleration command. This is **execution feedback**, not
the derivative of the nominal position spline or a new certified spline.

The progress clock uses signed forward error. If the aircraft is ahead, the
reference can catch up instead of slowing farther behind. For positive lag, the
remaining forward soft budgets are `sqrt(max(0, budget^2 - transverse_error^2))`.
Thus growing transverse error reduces available forward lag, while corrective
velocity itself is not multiplied by the progress slowdown.

Feedback velocity and its acceleration are carried across a successful gate
handoff. VIO hold freezes nominal progress and clears all feedforward/feedback
commands, as before. Feedback state resets when the planner stops. Handoff
identity, evidence, old-reference checks and stopping-tail fallback remain.

## Command budgets

The opt-in mode reserves 20% of the configured speed for correction and 10% of
the configured acceleration for changing that correction. Nominal acceleration
remains bounded by 2/3 of the total; the remaining acceleration bounds clock-rate
changes. Triangle inequalities bound the complete velocity/acceleration commands.
At the current 1 m/s, 1.5 m/s² trial profile this is:

- Nominal speed at most 0.8 m/s; feedback at most 0.2 m/s.
- Nominal acceleration at most 1.0 m/s²; feedback change at most 0.15 m/s²;
  clock changes use the remaining capacity calculated from the actual witness.
- Full tracking hard limit remains 0.16 m when the previous trial profile is used.

These are command bounds. They do not prove actual vehicle tracking, combined
command jerk continuity, or clearance through an unmeasured physical opening.
The nominal PVA witness does not certify the additional feedback as spline
kinematics. This mode therefore requires the explicit controller-aligned trial;
it is rejected for the geometry-certified execution mode.

## Diagnostics and startup

The offboard launch and both trial bringup wrappers forward
`planner_cross_track_feedback` (default false). The trial recorder now includes
`/offboard_mission/planner_tracking`, a Float64MultiArray with nine entries:

1. Signed forward error (m), transverse error norm (m), total reference error (m).
2. Added velocity feedback X/Y/Z (m/s).
3. Added acceleration feedback X/Y/Z (m/s²).

Errors are sampled before clock advance. Inactive outputs use zero entries;
use `planner_active` alongside this topic. Existing VIO hold can clear feedback
while errors remain nonzero. The gain and reserve fractions are fixed in the
node's policy for this experiment, rather than exposed as independent flight knobs.

This change does not enable automatic arming. Existing three-gate launch profiles
still require the operator's RC unlock. It does not add within-gate perception
replanning or map/odom landmark correction; those require separate identity and
trajectory validation, and should not be inferred from this execution fix.

## Validation

`analysis_tracking_components.cpp` is linked into a candidate-only CTest target.
A standalone compile without RACING_TRACKING_FEEDBACK_CANDIDATE allows comparison
against 6ced054. It uses the real MissionController with an explicit synthetic
plant, not a claimed identification of PX4.

Measured residual magnitudes (7.6 cm transverse, 13.4 cm height) motivate position-only
updates. Response time 0.2/0.4/0.6 s, acceleration feedforward transfer 0/1,
update windows 0.5/1/2.84 s and lateral position gain 0.3/0.9 per second give
36 deterministic cases. The baseline completes 30; the final candidate completes
36 with no previously passing case failing. The fixed reproduction changes from
3.21 s abort to 4.12 s completion (gate plus 0.30 m clearance), with maximum
reference error 11.48 cm. The strongest case still reaches 15.41 cm and slows to
0.069 clock scale; this is limited margin, not evidence of a solved real estimator.

The undisturbed model can be slower because speed is reserved for correction.
No claim is made that this version already outperforms the old successful
controller in actual flight. Review also covers VIO hold, unchanged hard abort,
command bounds and feedback continuity over two handoffs.

Detailed baseline/candidate traces are in the primary repository's
`analysis_outputs/tracking_component_regression_20260908/`; the original flight
analysis is in `analysis_outputs/continuous_trial_20260908_1628/`.
