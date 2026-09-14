# Simple lateral acquisition search between gates one and two

The operator reports substantial open space between the first and second gate.
The candidate therefore adds a small preset lateral search to the existing
height search. It does not depend on a backward recovery planner, completed
partial-frame geometry or uninterrupted inter-gate observations.

## Behavior

The feature is explicitly enabled through `second_gate_lateral_search_half_span_m`;
its default is zero, preserving the deployed controller's behavior. The local
test profile uses a 0.40 m half-span, 0.10 m/s lateral setpoint rate and 3-second
delay. Enabling requires the existing fixed-heading and search-hold modes.

Only acquisition of gate two, after exactly one completed crossing, is changed.
The existing post-crossing acquisition phase runs first. On entering
`GateSearchHold`, the controller records a fixed lateral-search anchor and gives
normal vertical scanning another 3 seconds. With the recorded approximately
1.5-second acquisition phase, the lateral addition starts roughly 4.5 seconds
after the first crossing, if no usable candidate has arrived.

The setpoint moves left, then right, at the configured rate between fixed
endpoints around the anchor. Forward position and the existing locked heading
remain fixed. Existing vertical scanning continues within its original bounds.
The anchor does not drift during repeated sweeps. New-target guidance takes
priority immediately through the existing coarse correction and confirmation
logic. Brief dropouts hold the target; expired candidates permit scanning again
without integrating paused time. Reacquisition of a previously aligned gate,
the initial first-gate search, gates three through six and row transfer do not
enable this additional sweep.

VIO search slowdown/hold also scales lateral movement. Candidate setpoints use
the existing arena/radius/height boundary predicate; rejection retains the last
admitted setpoint and reverses the sweep direction. This is a configured search
in the operator-described open area, not a sensor-derived obstacle-clearance
certificate. The half-span bounds the blind scan endpoints; existing visual
coarse correction retains its own limits and can move outside those endpoints.
After a later dropout, the scan returns toward its fixed interval at the bounded
rate, without an instantaneous clamp.

Configuration validation rejects nonfinite values, negative spans/delays,
nonpositive speeds, spans above 1 m, speeds above 0.3 m/s and an enabled delay
that cannot begin before search timeout. Only newly introduced settings are
subject to these bounds; the original vertical range is not narrowed.

## Verification and evidence boundary

Six new controller tests cover delay, left/right extent, rotated coordinate
conversion, setpoint rate, fixed forward/yaw, first-gate exclusion, fresh-target
priority, dropout hold/resume, VIO hold, arena-boundary reversal, invalid
configuration, and six-gate epoch/row-transfer compatibility. Four behavioral
tests failed before implementation; the first-gate exclusion case already
passed. The subsequent six-gate compatibility test also verifies no blind
lateral movement while acquiring gates three through six.

Full library/ROS executable build and both CTest targets pass (129 controller
tests plus 56 six-gate tests, 185 total). `ros2 launch --show-args` verifies all
three settings are exposed by the launch description without starting a node.

The test vehicle follows public setpoints with ideal tracking and receives
synthetic gate observations. Its completion of six gate epochs is not six-gate
real-flight success and does not prove that 0.4 m is the necessary lateral
correction for the recorded second gate. Live camera reacquisition and actual
flight response remain to be checked. NUC deployment and flight startup were
not changed by this local implementation; the operator's RC arming convention
is retained.

Test logs/XML, build log and launch-argument output are preserved in the main
workspace under `analysis_outputs/version_audit_20260907/second_gate_lateral_search/`.

## Candidate settings

The three new launch arguments are:

```text
second_gate_lateral_search_half_span_m:=0.4
second_gate_lateral_search_speed_m_s:=0.1
second_gate_lateral_search_delay_s:=3.0
```

They supplement the existing six-gate deployment profile; this document does
not replace it with defaults. The controller candidate is based on `c9b30f3`
plus the separate paused-search-time correction `c973a47`. Shared perception
and planning retain their separate version selection.
