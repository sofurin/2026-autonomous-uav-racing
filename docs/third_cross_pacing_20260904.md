# Third crossing pacing correction

Evidence: `gate_alignment_20260904_000848_912335`, third crossing began at
1788451860.01096 and exited Offboard at 1788451871.31145. Count stayed at 2;
no RowBrake/RowTurn transition occurred.

Correction to the initial analysis: the last published moving reference was NOT
the final trajectory endpoint. A zero speed-scale sample at t=9 s was a tracking
pause; reference motion subsequently resumed. The recorded scale integrates to
approximately 2.695 s of profile time over 11.3 s of wall time. The 0.26 m height
error cited initially used a position AFTER Offboard exit and is not evidence of
the pre-exit cause. At t=11 s, height error was about 0.054 m, with about 0.24 m
forward lag. Physical gate clearance still depends on perception/localization;
the user's observation alone is not used to bypass the crossing state.

The old soft governor starts reducing speed at 0.0875 m and holds at 0.2625 m
for a 0.35 m hard limit. Synthetic reproduction of 0.23 m along-track lag plus
0.05 m height error yields only 0.155 profile speed scale.

Change: for third-crossing lag BEHIND the reference, with cross-track error within
the existing crossing tolerance and yaw within 0.10 rad, the full/hold thresholds
are 0.50/0.90 of the same hard limit (0.175/0.315 m). Other cases retain 0.25/0.75.
The triangle-inequality step budget and pre/post hard checks remain. This increases
allowed lead, so this is a flight-test candidate, not a hardware tracking proof.
No change to physical crossing clearance, completion tolerance, speed/acceleration
limits, first/second-gate behavior, U-turn geometry, or VIO protections.

Validation: failing recorded-lag reproduction before implementation; 48 six-gate/
trajectory tests and 127 legacy tests pass after implementation. Full controller
build passes. Tests include stationary follower, delayed callbacks, restart,
cross-track protection and hard-error checks. Not yet deployed or flight tested.
