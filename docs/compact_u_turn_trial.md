# Compact U-turn trial (2026-09-03)

## Scope and assumptions

Opt-in replacement for the third-to-fourth gate transfer only. Gates 3/4 are
approximately coplanar, parallel, 2.5 m apart laterally, and traversed in opposite
directions. Correction after the flight on September 4: row 2 is on takeoff-body
RIGHT, as explicitly confirmed by the user. The U-turn translation, yaw progression
and boundary envelope are mirrored together. This differs from the historical
separate turn/shift convention; that disabled-mode behavior is not changed here.
The fourth-gate location is a layout prior, NOT a visual detection or obstacle map.
Altitude stays at the third-gate exit height; legacy acquisition handles gate 4.
Perception, gate ordering, and gates 1/2/4/5/6 crossing logic are unchanged.

## Trial settings

- `enable_compact_u_turn=true`; otherwise retain turn/shift transfer.
- `row_shift_right_m=2.5` (takeoff-body right for compact U-turn mode).
- `row_u_turn_standoff_m=1.2`: finish 1.2 m beyond the shared gate plane,
  pointing back toward gate 4. Not an independently measured gate-4 standoff.
- `row_u_turn_bulge_m=0.45`; `row_u_turn_max_forward_m=1.6`.
- `row_u_turn_speed_m_s=0.65`, acceleration `0.60 m/s^2`.
- `row_turn_yaw_rate_rad_s=0.60`.
- Third crossing stays at `0.90 m/s`, `0.60 m/s^2`, NOT the doubled-speed trial.

For a third-gate exit 0.8 m beyond the plane, the reference's maximum forward
extent is 1.4924 m. Its nominal duration is about 12.2 s, excluding entry braking,
settling and tracking/VIO pauses. The complete maneuver still stops at the third
gate exit before starting the curve: this first version removes the separate
in-place turn and lateral shift, not the entry brake.

The curve is a tilted half ellipse with quintic time scaling. Position and yaw
start/end at zero nominal velocity and acceleration. Yaw reverses continuously
with the curve parameter; it is NOT strictly tangent to the translation at every
point. Exact derivative bounds determine nominal duration. Tracking/VIO clock
pauses preserve speed bounds but can interrupt acceleration smoothness; emergency
hold/abort takes precedence. No new kinematic feedforward is enabled.

## Protection and limitations

The full curve is enclosed by a rectangle, checked against the configured radial
or polygon boundary. Polygon edges intersecting the rectangle are rejected,
including concave notches. This conservative check can reject a geometrically
feasible curve. Geometry rejection uses the existing abort/landing behavior; it
does NOT silently switch to another maneuver during flight.

Forward extent is a REFERENCE-position bound, not a bound on propeller clearance.
Airframe size, tracking error (existing 0.35 m hard limit), localization drift and
gate-placement error need additional real space. No fence/obstacle sensing or
collision-free certification is provided. Check actual clear space before flight.
No unseen gate is automatically considered crossed. At the endpoint, old guidance
is invalidated and fresh gate-4 acquisition is required.

## Launch and rollback

After building and sourcing the new controller plus the existing pinned camera,
OpenVINS, perception and shadow overlays:

```bash
bash scripts/launch_legacy_six_gate_u_turn_standby.sh --check-only
# After on-site verification, omit --check-only to start the stack in standby.
```

The wrapper delegates to the existing standby launcher, records bags, forces
`auto_start=false` and `allow_arming_command=false`. No mission-start service or
arming command is sent. The actual NUC pinned wrapper has NOT been updated by
this local implementation. Do not use the old binary for this mode.

Select the original `launch_legacy_six_gate_standby.sh` with
`enable_compact_u_turn:=false` to use separate turn/shift again. Do not change modes
or parameters in flight. A smooth start/stop ramp for that original in-place turn,
implemented in the preceding task, remains included.

## Local verification

- New tests first failed before the implementation existed.
- 47 trajectory/six-gate tests and 127 legacy controller tests passed.
- Includes nominal velocity/acceleration/yaw bounds, wrapped heading, endpoint,
  forward extent, concave boundary, invalid parameters, yaw pause, stale VIO,
  and six-gate completion with deterministic perfect-following telemetry.
- These are software tests, not SITL or a hardware flight qualification.
