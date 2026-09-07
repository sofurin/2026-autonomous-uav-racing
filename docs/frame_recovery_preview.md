# Recovery viewpoint preview from current boundary evidence

`preview_frame_recovery` consumes a `FrameBoundaryDiagnostic`, its exact measured
depth cluster and camera orientation, a current mission scope, two-clock age
information, and an explicit finite list of hypothetical world translations.
It returns a projection comparison. It is not connected to the mission
controller, and has no publisher, velocity, trajectory or execution permission.

## Contract

Every non-`OBSERVED` status produces no candidate advice. Confirmed input must
match the independently supplied current scope and paired geometry on source
instance, generation, target/world epochs, frame names and calibration ID.
Image timestamp, pose timestamp, source frame index and hypothesis ID must also
match. Source and receipt age are bounded by the smaller of the producer's
declared maximum age and the local limit (at most 0.5 s). Future timestamps,
invalid clocks, missing uncertainty or invalid numerical inputs produce no
advice. The caller supplies truthful receipt time and current scope; this pure
function is not a stateful source-order, publisher-health or clock-reset monitor.
Replayed/cached messages must still be rejected by any future live consumer.

Geometry must contain the full measured cluster, not the tracker's subsampled
anchor. The shared observer recomputes supported/contact masks and checks them
against the diagnostic; its unknown mask and view classification must agree.
The camera orientation must come from the sealed exact-image event parser, not
latest TF. Neither a mask match nor this comparison certifies physical target
identity. The offline reader requires exactly one matching cluster and aborts
if that join is ambiguous.

Inputs are capped at 32 candidates and 50,000 measured points. Candidate names
must be unique. Translation norm is bounded by an explicit maximum step (default
0.25 m, hard maximum 1 m). Configuration and all error terms must be finite.
Malformed candidates reject the request rather than silently shrinking its list.

## Projection and ranking

Only fixed-attitude translations are compared. For a measured camera point `p`,
world translation `d` and current world-from-camera rotation `R`, the proposed
camera point is `p - R.transpose() * d`. This correctly distinguishes world up
from optical image up. Actual aircraft attitude changes during movement are not
predicted by this model.

A positive optical point error bound `e_point`, candidate translation error
bound `e_move`, and current orientation error bound `theta` are mandatory.
The candidate point error radius is conservatively inflated by
`e_point + e_move + 2 * norm(d) * sin(theta / 2)`.
Common current-pose translation cancels in this relative calculation. The radius
is enclosed in a coordinate box. With strictly positive depth, perspective
ratio extrema occur at box corners. Points at/behind the camera, nonfinite
projections or overflow invalidate that candidate's projection.

The four image-edge margins are computed over **all measured points**, including
a declared pixel inset (default 8 px). Bounds are retained for both current and
candidate margins. Focus is the minimum horizontal margin for `HORIZONTAL`,
minimum vertical margin for `VERTICAL`, or minimum of all four for `BOTH`.
All four edges also participate in the support-retention test, so improving
one axis cannot excuse losing the other axis.

For each edge, the candidate lower margin must be at least
`min(0, current_upper_margin)`. Thus it must either put the support inside the
inset, or conservatively improve an already-negative margin. Failure means this
inset-retention requirement was not established; it does not prove a collision
or that a point really disappeared. In particular, the hypothetical hold
candidate can fail this test when current data already contacts an image edge.

The focus-gain lower bound is candidate lower focus minus current upper focus;
its upper bound uses the opposite endpoints. Candidates need at least 3 px of
lower-bound gain by default. A unique preferred projection additionally needs
its lower gain to exceed every other eligible candidate's upper gain by the
declared winner gap (default 3 px). Otherwise the result is `Ambiguous` or
`NoImprovement`, with no preferred index. Complete observed boundaries return
`NotNeeded`. No missing side is completed, moved or relabelled by this process.

These are conservative model bounds evaluated with ordinary floating-point
arithmetic, not a formal interval-arithmetic or flight-clearance certificate.
They do not predict occlusion, newly visible/hidden edges, the aircraft swept
volume, dynamics, tracking stability, or collision-free space behind the camera.

## Verification on 2026-09-07

Fifteen new C++ tests cover directional sign and world-frame conversion, corner
retreat, ambiguous choices, no improvement, complete/non-observed input, scope
changes, exact source pairing, expiry under a paused source clock after receipt,
mask mismatch, invalid numbers, step limits, uncertainty monotonicity, and
projection at the camera plane. Independent direct projections of perturbed
points and rotated poses lie inside the computed margins. Ten behavioral tests
failed against the initial empty implementation. The new 15 tests and the
existing 231 perception tests pass.

The latest recording was replayed through the actual diagnostic node to capture
complete typed messages. This run yielded 177 confirmed images out of 283;
the earlier run yielded 176. The latest-pending-image queue and near-simultaneous
multi-topic delivery make callback scheduling relevant. The new comparison uses
the captured messages in `input_diagnostics.jsonl`, not the previous count or
an assumption of deterministic DDS callback ordering.

With equal 0.20 m hypothetical translations, a 0.02 m point error, 0.02 m move
error and 0.035 rad orientation error, 27 frames admit a preferred backward
projection, 150 confirmed frames give no improvement, and 106 unconfirmed
frames give no advice. World-up translation has a negative focus-gain **upper**
bound in 62 confirmed frames, world-down in 146, and forward in all 177. These
are model comparisons of the measured support, not measured effects of flying
those motions. All 177 backward candidates meet the support-retention test,
but only 27 clear the gain threshold. No error budget was reduced to improve
these counts, and none is an approved operating value.

## Replay

Build target `offline_frame_recovery_preview` in `racing_planning_ros`, then run:

```bash
offline_frame_recovery_preview AUDIT_ROOT rc_latest DIAGNOSTICS_TXT > candidates.csv
```

The input directory contains the earlier `boundary_tracking_calibration.txt`,
`boundary_tracking_rc_latest_frames.txt`, `boundary_tracking_rc_latest_odom.txt`
and per-image `second_gate_audit/rc_latest/INDEX.bin`. The reader obtains each
orientation through the existing sealed parser. For a newly received offline
message, source-now is its recorded publication timestamp and receipt age is
simulated as zero; age failure cases are tested separately.

Each whitespace-delimited diagnostic line contains source/publication/pose
nanoseconds, source index, source instance, generation, target-valid, target
epoch, world epoch, hypothesis ID, diagnostic-only, status, observation count,
supported/unknown/contact masks, view requirement, maximum source age in
seconds, camera frame, world frame and calibration ID, in that order. Lines
remain in delivery order; the last diagnostic for each image source is used.
The companion `run_frame_recovery_preview.py` in the main workspace audit
directory converts the captured full message JSONL and records its input copy.

Outputs are under `analysis_outputs/version_audit_20260907/` in the main workspace:
`frame_recovery_preview_rc_latest/` contains exact message inputs, parameters,
candidate CSVs, summary and the projection-gain plot. Test logs/XML and the
Chinese `FRAME_RECOVERY_PREVIEW_REPORT.md` are alongside it. Online recovery
still requires a causal visibility model for missing structure and separately
verified motion/space constraints; no flight launch/configuration was changed.

The subsequent [historical-depth coverage audit](recovery_space_witness.md)
checks these 27 backward viewpoints using 499 exact-pose raw images. It adds
diagnostic evidence only; the preferred projection is still not an executable
recovery action.
