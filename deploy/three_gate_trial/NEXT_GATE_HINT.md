# Next-gate height search cue

The 2026-09-08 17:28 flight briefly produced a guidance vector for a higher,
farther rectangle while gate 1 was still executing. The following invalid
frames and target-epoch transition discarded that useful search information.
The first gate then stopped and spent several seconds acquiring gate 2.

`next_gate_search_hint:=true` retains that observation separately from the
active gate and uses its world height during gate-2 search. It defaults to
false and requires the controller-aligned continuous three-gate trial. This
increment covers the first rectangle -> second rectangle transition only.
It does not implement multi-gate trajectories or change the stop/handoff tail.

## Behavior

A valid guidance-vector callback captures receipt-time local pose and the
image source stamp. Both image latency and local-pose age must be at most
100 ms, with nonnegative ages. This is a bounded-age approximation using the
existing guidance convention, not source-time pose interpolation. The cue
must lie at least 1 m forward of the frozen current gate, within 1 m laterally
and vertically of that gate, and within the configured flight/search bounds.
Forward camera distance must be in (0.25, 4] m. These gates select a search cue;
they do not prove that the object is the next physical gate.

A single valid sample may suggest a search height. It never provides passage
admission, gate-acquisition evidence, a planner witness or a completed count.
Invalid frames retain the cue; duplicate/out-of-order stamps do not refresh it.
Conflicting far observations separated by more than 0.30 m clear the cue.
Retention is bounded to 7 seconds from the last accepted source stamp.
Estimator resets, invalid localization, VIO sanity failure, entering alignment,
mission restart and termination clear it. Frames predating invalidation cannot
recreate it.

The original crossing and stopping spline finishes before the cue can act.
During gate-2 GateSearchHold, with no active spline or fresh/provisional target,
the search reference moves toward the remembered NED Z at
`next_gate_hint_vertical_rate_m_s` (default and maximum 0.30 m/s). Per-update
advance is capped to 100 ms and scaled by the existing VIO search hold/slowdown.
Horizontal position and heading remain fixed. New visual guidance takes
priority and must pass the original acquisition/alignment/admission rules.
Expired or unusable cues return to ordinary search. A wrong cue can delay
ordinary scanning until expiry; retention is not evidence of correct identity.
The speed is a position-reference slew bound, not a guarantee of actual speed
or acceleration. It is distinct from the previous blind-search 0.15 m/s rate.

## Diagnostics and validation

`/offboard_mission/next_gate_hint` is a Float64MultiArray with seven values:
valid, last source time (seconds), target epoch (1 in this increment), accepted
observation count, world center X/Y/Z (NED). Check valid before using the rest.
The trial recorder includes this topic. All three launch layers forward both
parameters; no automatic arming or startup behavior is added.

Tests cover a brief higher-gate view surviving invalid frames and the first
handoff, no change to the active spline, bounded vertical-only search, no
memory-only gate completion, wrong/active gate rejection, stale/future/invalid
ages, out-of-bound geometry, conflicting and duplicate observations, reset
invalidation, VIO hold, expiry, disabled operation, and differing gate shapes.
A real 17:28 sample is rigidly transformed into the test fixture and passed
through the real MissionController cue-admission API. That snapshot check does
not simulate how the changed motion would affect future images or localization.

This is the first information-reuse increment. Multi-gate tracking and rolling
trajectory optimization remain separate work; the first gate still executes
its stopping tail if no fresh handoff is available. Do not claim this change
eliminates the measured 6.52-second gap before a new flight verifies it.
