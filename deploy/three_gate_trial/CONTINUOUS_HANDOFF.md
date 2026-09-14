# Continuous three-gate handoff candidate

The deployed b13a31b executor plans a smooth trajectory inside each gate crossing,
but ends each one with zero velocity and waits for its clock to finish before
acquiring the next gate. Smoothness inside a segment does not give continuity
across gate transitions.

## Implemented behavior

- The first gate keeps the existing takeoff/alignment admission.
- For gates 1 and 2, both measured position and the executing reference must clear
  the frozen gate plane by `planner_handoff_clearance_m`. Horizontal and vertical
  offsets must satisfy their crossing limits. Tracking and clock faults are
  checked before a gate can be counted.
- At physical clearance, the target epoch advances and previous observations and
  acquisition evidence are invalidated. Perception can acquire the next gate
  while the executor continues publishing the old stopping tail with P/V/A.
- A fresh, confirmed next target with matching shadow epoch, center and normal
  can replace that tail. The replacement starts at the old reference's P/V/A
  for the current command time, including its nonzero velocity. It must pass the
  same continuous dynamics, control-hull and mission-boundary checks.
- Handoff is currently restricted to full execution-clock speed, healthy VIO,
  a reference within the full-speed tracking region, and a forward-facing next
  gate (normal within 0.35 rad of the current yaw). Stale or rejected candidates
  leave the old tail intact. A distant seam caused by a delayed update is rejected
  before replacing the tail.
- If no admissible target arrives in time, the existing tail ends at zero speed,
  then the normal alignment/search states take over. Gate 3 always finishes its
  stopping trajectory and uses the existing descent.

This is conditional continuous handoff for a forward row of three gates. It does
not yet plan a whole six-gate course, execute a continuously updated obstacle
map, or optimize a turn to an unseen next gate. Unknown opening sizes remain
uncertified; the explicit trial operates under the existing training experiment.
The first-gate alignment admission and the later moving admission are different.

## Candidate launch arguments

All defaults preserve the prior opt-in three-gate mode with handoff disabled and
the 0.65/0.6/0.08 reference limits. The following is the **offline-tested candidate**,
not a record of deployment or real flight:

```text
enable_planner_three_gate:=true
planner_controller_aligned_trial:=true
planner_continuous_handoff:=true
planner_handoff_clearance_m:=0.30
planner_stopping_clearance_m:=0.80
planner_max_speed_m_s:=1.0
planner_max_acceleration_m_s2:=1.5
planner_tracking_allowance_m:=0.16
planner_tracking_full_speed_fraction:=0.6
planner_tracking_hold_fraction:=0.9
auto_start:=false
allow_arming_command:=false
gate_count:=3
enable_three_plus_three:=false
```

The 0.80 m value specifies the endpoint of the fallback stopping tail, not a
required pause or a claimed observed free-space distance. Its control hull must
remain inside the mission boundary. Nominal spline acceleration uses two thirds
of the 1.5 m/s² budget; the remainder supports execution-clock changes.

The candidate starts reducing reference-clock speed at 9.6 cm, requests a hold
at 14.4 cm and retains a hard abort at 16 cm. This changes a trial execution
tolerance; it is not proof that any unknown opening has 16 cm clearance.
The 8.1 cm error sample from the failed flight no longer immediately aborts or
reduces the clock under this configuration. A regression verifies that the hard
abort still occurs beyond the new budget. No claim is made that the underlying
physical/estimator deviation is thereby eliminated.

The existing 0.4 s acquisition hold, 0.6 s evidence window and four observations
remain supported. Old completed gates, wrong shape/epoch and stale observations
cannot authorize the new segment. Automatic arming remains disabled.

## Evidence and limits

Tests cover nonzero-velocity PVA handoff, no-next-target stopping, old-epoch
rejection, faults before counting, a delayed command seam, VIO hold and manual
arming. Recorded first-three-gate admission fixtures retain the original
geometry and dynamic checks. A feasible-duration bracket is refined eight times;
this reduces the coarse 20% duration-step overhead, without claiming a global
minimum-time solution.

The deterministic model uses position P=0.9/s, a 0.2 s velocity response and
per-axis acceleration saturation of 1.5 m/s². For the first two seconds it adds
0.0179 m/s and 0.0188 m/s to reported Y/Z position integration, without changing
reported velocity. This reproduces the order of the logged position/velocity
integral residual, not its unknown root cause.

With identical course/model and a 16 cm tracking budget:

| New executor configuration | Three-gate time | Intermediate stops |
| --- | ---: | ---: |
| 0.65 m/s, 0.6 m/s², stop each gate | 18.18 s | 2 |
| Same limits, continuous handoff | 13.80 s | 0 |
| 1.0 m/s, 1.5 m/s², stop each gate | 12.61 s | 2 |
| Same limits, continuous handoff | 9.22 s | 0 |

The table uses a 0.06 s acquisition hold and three observations to isolate
handoff mechanics. A separate candidate test uses the deployed 0.4 s hold,
0.6 s window and four observations: 9.29 s, two handoffs at approximately
0.55 m/s, maximum reference error 2.58 cm, no interrupted planner outputs.
These times start at the first crossing and exclude takeoff/alignment.

This is model validation, not SITL, a replay of a real aircraft under the new
commands, or a comparison proving superiority to the successful old six-gate
flight. Real success rate, actual tracking deviations and end-to-end flight time
remain the acceptance criteria. The NUC b13a31b deployment is unchanged by these
local source changes.

Final local validation: 221 gtests passed. The controller was launched through
`offboard_mission.launch.py` on localhost-only ROS domain 197; its parameter
service reported all candidate values and state `standby`, with automatic start
and arming commands disabled. The full camera/VIO hardware launch was not run.
The final Release-model candidate's maximum measured `update` was about 0.89 ms
on this WSL host, which is not a NUC full-load worst-case timing guarantee.
