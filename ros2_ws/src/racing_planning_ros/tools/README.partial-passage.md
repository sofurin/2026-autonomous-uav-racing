# Partial-passage world continuity probe

`partial_passage_shadow_node` consumes the independent partial-passage
assessment and OpenVINS odometry. It is disabled unless `shadow_enabled=true`,
has no flight launch entry, and publishes only `PartialPassageShadow` on
`/perception/gates/partial_passage_shadow` by default. It never changes the
existing `GateTrackManager`, `GateDetection`, MINCO selection or PX4 commands.

The input camera event is sealed using the existing `OpenVinsEventStateParser`:
the exact image timestamp and frame index must match a valid same-time
transform, interpolated from bounding odometry samples where necessary. There
is no latest-pose lookup or extrapolation fallback. The new producer needs the
same explicit `openvins.*` extrinsic, time-offset, interpolation-gap and
transform-uncertainty parameters as the existing shadow parser. See the
verification script for parameter names; its identity calibration and static
VIO are synthetic fixtures, not NUC calibration.

The continuity check is deliberately separate from the complete-gate tracker:

- At least three valid inputs spanning at least 0.15 s are required; source
  gaps above 0.3 s restart the count. Source and steady receive age limits are
  0.5 s, further limited by the assessment's source-age limit.
- After confirmation, a fresh, ordered `NO_REGION` with fully cleared geometry
  and unchanged assumptions may retain support internally. It immediately
  publishes an empty result with count zero, including to late subscribers.
  Recovery requires new valid geometry, its exact-time VIO transform and the
  original anchor checks. Source gap and both age limits are measured from the
  last valid geometry, never from an empty message. Unconfirmed evidence cannot
  accumulate across absence. `consecutive_samples` counts valid support samples
  and may span this bounded gap only after confirmation.
- Geometry is compared in the world frame with the first accepted anchor,
  never with a moving average. A centre shift above 0.3 m or orientation change
  above 0.2 rad latches `IDENTITY_CHANGED`. These are diagnostic association
  thresholds, not calibrated physical error bounds or permanent identity proof.
- Rectangle orientation comparison treats reversing both in-plane axes as an
  equivalent basis (a half-turn about its signed normal). This prevents an
  eigenvector sign change from appearing to be a new gate. Normal reversal,
  90-degree width/height exchanges, genuine rotation and center displacement
  still face the original limits. The published geometry retains the current
  observation's representation; its width-axis sign is not a flight heading.
- Profile/size/error changes also latch identity change. Invalid/ambiguous
  inputs, expiry and missing odometry clear the public geometry; they do not
  silently erase the anchor. A genuinely new mission epoch or re-entry into
  `takeoff` resets it. Repeating an epoch does not reset it.
- Every accepted geometry input must have a finite convex polygon, coplanar target
  inside it, and dimensions/region consistent with its declared footprint and
  margins. This checks message self-consistency, not the truth of dimensions.
- The node retains at most one pending image assessment and waits at most
  0.5 s of steady time for odometry. The existing parser has a bounded 128-sample
  buffer. Source order survives mission resets; a restarted image producer or
  backwards ROS clock requires restarting this shadow session as well.

Only `CONSISTENT` carries geometry. Other results have empty polygons and zero
pose/target fields. Consumers must independently check age if the producer
stops. Correlate the original assessment by source image time/index to recover
the exact size/error assumptions. A transformed polygon is not inflated by VIO
uncertainty and does not certify world-frame clearance. `assessment_only` is
always true and `path_clearance_checked` is always false: there is no swept-body
trajectory, gate-thickness or unseen-obstacle check in this node.

## Reproduce the local ROS check

After building the current `racing_interfaces`, `racing_planning` and
`racing_planning_ros` and the preceding perception executable:

```sh
source /tmp/passage-shadow-install/setup.bash
ROS_DOMAIN_ID=182 ROS_LOCALHOST_ONLY=1 /usr/bin/python3 -s tools/verify_partial_passage_shadow.py \
  /tmp/passage-runtime-install/racing_perception_cpp/lib/racing_perception_cpp/partial_passage_assessment \
  /tmp/passage-shadow-install/racing_planning_ros/lib/racing_planning_ros/partial_passage_shadow_node \
  /tmp/first_frames_full_20260905/frame_00296.436.depth.bin /tmp/passage-shadow-evidence
```

The script repeats one recorded partial-gate image under a static synthetic VIO
scene. It verifies both ROS producers, transformed target preservation, waiting
and expiry, short-dropout recovery with empty late-subscriber output, repeated
absence expiry, equivalent rectangle axes, epoch reset and assumption-change
latching. It is not a replay of
the flight's actual trajectory and does not measure recognition accuracy or
crossing speed. The C++ regression separately exercises moving cameras and a
stationary world gate through real parser-sealed events.

## Conditional single-passage MINCO in the rolling node

`rolling_minco_shadow_node` now has an optional `partial_passage_minco_enabled`
component (default false). When enabled it consumes the same independent
assessment and mission epoch/state, with its own event parser using the rolling
node's frozen OpenVINS calibration. A separate parser avoids treating the
assessment and complete-detection batch for one image as a source replay.

Only a current three-sample consistent passage can call the existing global
MINCO backend. Its request uses the exact event-time OpenVINS head, the current
conditional target as one interior knot, and a nominal zero-derivative endpoint
beyond the plane along its signed forward normal. Timing uses the existing
`minco.*` policy. It does not invent measured full-frame dimensions, construct
an `OrderedFreshGatePrefix`, update a complete-gate track, or send old-controller
guidance. Complete-gate selection and conditional planning remain separate
outputs inside the same rolling node until their association contract is added.

The rolling component retains up to 32 received assessments while waiting for
their exact VIO state. Each entry keeps its original steady receive time and
the existing 0.5 s source/receive expiry; new arrivals cannot extend that wait.
Events enter strictly in increasing source time and index, and are consumed
in that order. Older queued events may contribute confirmation evidence but
never invoke MINCO or publish a superseded trajectory. Only the newest received
assessment can produce a candidate. A newest `NO_REGION` immediately withdraws
geometry even if an earlier event is still waiting for VIO. Queue overflow,
invalid input, expiry and scope changes discard pending evidence; source-order
watermarks survive resets. This queue is specific to the rolling component;
the standalone `partial_passage_shadow_node` probe described above is unchanged.

`/planning/shadow/partial_passage_minco_result` publishes
`PartialPassageMincoShadow`: source image/epoch, complete original assumptions,
world target/polygon, two durations, generator/profile/hash, and 65 numerical
trajectory samples (start, passage knot at sample 32, endpoint). These are
actual backend results, not placeholder trajectories. All candidate fields are
empty unless `STATUS_CANDIDATE_BUILT`. Backend failure remains distinct from
unconfirmed/no-state input and is not proof of physical infeasibility.

New input awaiting odometry immediately withdraws the previous candidate.
Absence, invalid input, epoch changes, identity conflict and source/steady expiry
also clear it; a bounded confirmed dropout can recover only on new geometry.
The publisher is transient-local so late subscribers see the cleared result.
Disabled mode has no additional partial input or result interface. Like other
messages, consumers must check age if the entire process stops.

This increment does **not** yet merge partial/full tracks or extend a conditional
prefix over multiple gates. Its world polygon has no added VIO/extrinsic erosion;
the stop knot, sampled curve and passage knot do not prove free space, gate
thickness, continuous swept-body clearance, braking or dynamic feasibility.
`shadow_only` and `candidate_only` remain true; `path_clearance_checked` false.
Unknown trusted derivatives in the OpenVINS head retain the existing explicit
zero-derivative convention. This component is not a flight-readiness result.

`verify_partial_minco_runtime.py BINARY ASSESSMENT_REPLAY_JSON OUTPUT` runs in
localhost ROS domain 184. It repeats a recorded positive assessment with clearly
synthetic static VIO, exercises actual rolling-node backend calls, confirmation,
absence/recovery, missing-state expiry, late subscribers, epoch and duplicate
rejection, delayed VIO for three queued images, newest-only candidate publication,
queued absence/scope reset, duplicate pending images, backlog expiry and a
33-image acknowledged burst that rejects overflow without resurrection. It also
checks that disabled mode has no partial interfaces. Source ROS
and the matching generated interfaces before invoking it with `/usr/bin/python3 -s`.

## Partial/full association diagnostics

With `partial_passage_minco_enabled`, the rolling component also logs
`stage=partial_full_association` for adapter-accepted full-stream events. It
compares the latest confirmed partial region available when the full callback
runs. Both exact source stamps/indices are recorded; frame, calibration,
mission floor, source order and the partial source/steady age limits must agree.
No full event refreshes the partial anchor. Explicit clears, rejected conditional
updates and mission resets discard it. `NO_REGION` may retain the last confirmed
sample for its remaining lifetime; that historical sample is not a currently
usable passage region. This is a bounded handoff probe, not a persistent physical ID.

Status values are: 0 no fresh partial evidence, 1 no compatible full rectangle,
2 unique nominal match, 3 ambiguity, 4 nearby shape conflict, 5 invalid input.
Nominal compatibility uses the existing partial-anchor limits (0.3 m center
distance, 0.2 rad signed normal angle). A nearby circle blocks rectangle handoff;
two compatible rectangles are ambiguous regardless of list order. Partial
entries on the full stream cannot count as full evidence. Low planning quality
does not hide nominal compatibility; it also does not gain planning eligibility.

The result has no track ID, polygon, confirmation or trajectory authority. Logs
explicitly retain `uncertainty_checked=0 identity_confirmed=0`. In particular,
the two streams' uncertainty envelopes are not compared or reduced, and the
probe does not alter either planner's confirmation history. The runtime check
exercises a unique match, ambiguity, expiry and epoch reset on the actual node;
the C++ tests also cover the next gate, reversed normals, circle conflicts and
malformed inputs. A missing match can reflect callback availability as well as
geometry; logs are not a complete offline search over all past observations.

## Conditional-region error precheck

`conditional_region_overlap` intersects one or two convex polygons already in
the same 2-D plane, after adding each polygon's explicit isotropic error bound.
It accepts either winding and at most 32 vertices per polygon; invalid,
nonconvex and degenerate inputs cannot return usable geometry. Caller-owned
identity, source age, plane alignment and physical/error assumptions remain
required. It does not infer cancellation of correlated errors.

The partial bridge now applies this helper to each confirmed partial region,
adding the sealed event's translation bound plus maximum camera-vertex range
times rotation bound. Existing body/model/pose/tracking/safety erosion is already
in the source polygon and is not repeated. `stage=partial_region_budget` records
exact source stamp/index, added budget, remaining area and status (0 invalid,
1 empty, 2 nonempty). This is a sufficient diagnostic for the supplied polygon,
not a whole-body/swept-trajectory clearance check or impossibility result.

`stage=partial_full_region_precheck` attaches that cached result to a fresh
association probe and distinguishes current partial geometry from retained
history. Every new partial input withdraws current eligibility until its exact
event is confirmed; NO_REGION or waiting VIO cannot relabel history as current.
Existing epoch, calibration, source/steady expiry and ambiguity checks remain.

**Integration boundary:** this error precheck still evaluates the partial
polygon only. The common nominal comparison below now uses both polygons, but
does not establish complete uncertainty coverage. `full_region_checked=0` here
continues to mean the full region has not passed the required error checks.
Neither precheck transfers confirmation or changes MINCO output eligibility.
All numerical candidates remain `candidate_only=true`,
`path_clearance_checked=false`.

`verify_partial_region_budget_replay.py REPLAY_DIRECTORY` pairs runtime logs to
exact assessment sources and independently checks erosion feasibility via
SciPy's maximum-inscribed-circle LP. The actual-node runtime test also checks
the narrow recorded region and withdrawal of current eligibility on absence.

## Common full/partial region representation

`WorldPassageRegion` now represents both kinds of region; `complete_frame` is
an observation attribute. `WorldPartialPassage` is a compatibility alias to this
same type. The sealed full-observation adapter retains nominal opening sizes,
world width/height axes, raw source-detection ordinal and source-frame error
bounds alongside the sorted core observations. Sorting keeps each pair together;
rejection, move and snapshot consumption clear the extra geometry. Existing
GateTrack values, ordering and uncertainty bounds are unchanged. No unavailable
in-plane angle bound is filled in: its sentinel remains negative.

On a unique fresh nominal match, the bridge creates a full rectangle in this
same representation, using matching nominal opening dimensions and the partial
assessment's declared plane body/tracking/safety footprint. It compares the two
polygons with `common_nominal_passage_region`, mapping full-plane vertices along
the reference crossing direction into reference plane coordinates. This is a
nominal conditional comparison: the partial input already includes its model
and pose erosion, while the full polygon here has **not** had its detector and
orientation uncertainty removed. Its nonempty overlap is not robust free space.

`stage=unified_passage_region` reports the raw full-detection ordinal, nominal
intersection area and full source/world error bounds. `common_rigid_transform`
is true only for the exact same source frame/token and equal sealed transforms
and bounds in the already validated calibration/scope. A common rigid coordinate
change leaves this relative geometry unchanged; cross-frame transforms are not
treated as shared. This flag does not remove camera/body extrinsic or trajectory
errors or change the existing partial world-error precheck.

`orientation_bounds_complete=0 crossing_authorized=0` remain explicit. Geometry
is now shared, but persistent identity, confirmation history, assessment input
processing and the two MINCO entry paths are **not yet merged**. The intended
next layer is one obstacle record updated by full/partial evidence, preserving
constraint provenance and uncertainty before a common planner consumes it.

## Mission-scoped complete-gate previews

`mission_epoch_preview_enabled` (default false) fixes a separate integration
gap: the rolling node previously had no mission-epoch input or crossing receipt,
so after latching its first target it kept trying to rebind that same target when
the mission moved to another gate. In this optional diagnostic mode, every
changed target epoch or transition into `takeoff` starts a **new local preview**.
It clears the selector, tracker and pending images, uses a fresh tracker source
instance, and initializes a provisional frame from an exact event's VIO state.
Before first target acquisition, current confirmed full observations refresh
that local position/heading, so empty imagery at the epoch boundary cannot freeze
the heading before a search turn. Track evidence is retained during this frame
refresh. Once the first target is acquired the frame stays fixed until the next
scope; missing or ambiguous observations after acquisition cannot reanchor it.
Source-order validation and the VIO buffer persist. Images before the reset time
cannot establish the new scope. Repeated epoch/state values do not reset it.

This does not invoke the core's certified completion/crossing APIs. Local slot
indices restart at zero and do not describe global course progress. The existing
configured leg topology remains a diagnostic assumption; this mode does not
assert that the recorded four-epoch course has the configured six-gate topology.
The configured tracker source ID and successive IDs must be reserved for this
node lifetime. Source overflow and ROS clock rollback latch the preview closed;
a process/session with valid new provenance is needed after a clock rollback.

`/planning/shadow/preview_scope` is a transient-local `PlannerPreviewScope`
lifecycle message. Consumers of this optional mode must subscribe to it, discard
cached complete selections/results on scope changes, and accept later messages
only with matching tracker source, world/clock epochs and a source stamp at or
after the scope floor. Reject results arriving before their scope is known;
cross-topic arrival order is not guaranteed. Continue enforcing result freshness
if the source stops. No fabricated empty sealed selector result or trajectory is
published to stand in for a reset. Partial-passage output retains its independent
epoch/lifecycle contract, and the two geometry representations are not yet merged.

`verify_mission_preview_runtime.py BINARY OUTPUT` uses localhost domain 185 and
synthetic gates/VIO with explicitly small synthetic uncertainty bounds. It
checks actual MINCO prefix growth 1 → 2 → 3, new-target reconfirmation after an
epoch boundary, withdrawal of queued/old source images, repeat/late-subscriber
behavior, acquisition after an empty-frame search turn, a fixed acquired frame
under a later camera turn, clock rollback without odometry, and absence of these new interfaces
when disabled. Its synthetic bounds do not change the hardware profile or prove
multi-gate recognition in recorded/live images.
# Unified full/partial shadow pipeline (2026-09-06)

`unified_passage_shadow_node` is the optional replacement for the separate full
and partial shadow planning paths. It joins `GateDetectionArray` and
`PartialPassageAssessment` by exact source stamp/index, obtains one event-time
OpenVINS transform, merges same-image evidence, updates one obstacle store, and
calls one MINCO builder for a currently confirmed prefix of one to three gates.
Full → partial → full changes evidence fields, not the target ID or confirmation
counter. Two products from one image supply only one support sample.

The detector producers remain separate because complete apertures and partial
regions carry different evidence. Neither producer owns the new target history
or chooses a planner. The legacy shadow executables remain available for baseline
comparison; do not start them as additional planners in a unified replay. The old
controller continues using its existing public detector topics.

The node publishes only `/planning/shadow/unified_passage_result`. Every output
has `shadow_only=true`, `candidate_only=true`, `crossing_authorized=false`, and
`path_clearance_checked=false`. Invalid/missing/ambiguous/stale input clears all
trajectory and gate geometry, including the transient-local last message.
`source_mask` is 1 for complete, 2 for partial, and 3 for same-image merged
evidence. Unknown angular errors remain negative. `error_region_checked` checks
only the additional isotropic positional erosion of the nominal plane region;
it does not include all orientation/body/path uncertainty. A numerical candidate
may still be emitted when that diagnostic region is empty, explicitly without
crossing authorization.

Association uses fixed 0.3 m / 0.2 rad nominal anchors, equivalent rectangular
in-plane axes, three image samples spanning 0.15 s, a 0.3 s support gap, and 0.5 s
source/steady freshness. At most eight records and 32 joined images are retained.
Only current-image confirmed geometry enters the prefix. A missing active gate
cannot be replaced by the next gate. Mission epoch/takeoff resets the scope;
these events are diagnostic boundaries, not verified crossing receipts.

An unavailable/rejected full conversion cannot provide negative evidence about
the independently valid partial region. Conversely, a valid same-image conflicting
full observation makes the merged image ambiguous. Missing topic counterparts
wait for pairing or expire; they never confirm anything.

The shipped `config/unified_passage_shadow_recorded_20260905.yaml` defaults to
`enabled: false`; it is not included in any hardware launch. Its extrinsics and
error assumptions refer only to the recorded session. After building/installing
the new interfaces and planning package, the offline tools are:

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=183
python3 -s tools/replay_unified_passage.py DATASET_ROOT 0.4 unified_pipeline \
  --perception-prefix /tmp/passage-runtime-install/racing_perception_cpp \
  --planning-binary /tmp/passage-minco-build/racing_planning_ros/unified_passage_shadow_node
python3 -s tools/verify_unified_passage_replay.py DATASET_ROOT unified_pipeline unified_region_0p4x

export ROS_DOMAIN_ID=186
python3 -s tools/verify_unified_passage_runtime.py \
  /tmp/passage-minco-build/racing_planning_ros/unified_passage_shadow_node \
  DATASET_ROOT/partial_queue_0p4x/assessment_replay.json DATASET_ROOT/unified_runtime
```

Run these commands from the package source directory after sourcing the isolated
ROS install. The replay dataset includes `subset.tar`, recorded detector/OpenVINS
parameter JSON, and the adjacent `passage_shadow_20260905/partial_passage_assessment.yaml`
used by the earlier baseline. All sensor timestamps and arrival ordering are
preserved. Host scheduling pauses shift the wall schedule instead of bursting
through the detector rate limit; transport statistics include that shift. This
replay does not establish real-time processing speed or flight readiness.
## Whole-curve plane-contact audit

After a unified replay, run `python3 -s tools/audit_passage_curve.py REPLAY_DIRECTORY`.
Its five regression cases run with `python3 -s tools/test_passage_curve_audit.py`.
The audit reconstructs and verifies each published quintic piece, solves gate
plane contacts using stationary-point partitions, and checks every contact
against the nominal and additionally position-eroded polygons. It rejects
unresolved coplanar pieces and catches earlier/tangent contacts that a crossing-
knot-only check would miss. This is a floating-point diagnostic, not an interval
proof or a swept-body collision check; it never grants clearance or flight flags.

For the shared rectangular score correction, append `--rectangle-quality-only`
to `verify_unified_passage_replay.py`. That mode permits only nondecreasing quality
and geometry-confidence changes on complete rectangles; source identity, shape,
geometry and old-controller Boolean sequences must remain exactly identical.
`verify_rectangle_score_replay.py DATASET_ROOT NEW_RUN BASELINE` independently
checks the former recorded low-score interval and unchanged partial assessments.

## Offline three-dimensional body-envelope sensitivity

Run `python3 -s tools/test_body_envelope.py` for seven independent geometry tests.
After the independently verified recorded replay, run:

```bash
python3 -s tools/audit_body_envelope_replay.py DATASET_ROOT rectangle_score_0p4x \
  --center-offset-body-m 0 0 0
```

The explicit offset is an assumption in VIO IMU/body coordinates, not calibration.
The user's prop-inclusive measurements are 330 × 330 × 150 mm; the diagnostic
uses the proposed conservative 400 × 400 × 200 mm box. It computes image-time
projection and arbitrary-axis rotation-ball sensitivity at 0/5/10/15/20 degrees.
None of those angles is a future flight limit. The source-time pose comes from
the original odometry and calibrated time offset, not the later recorded flight.
The user's center approximately coincides with the flight-controller IMU; residual
offset and box-axis alignment remain unquantified.

Only unmerged aligned rectangular regions support this exact replacement of the
old body erosion. All other shapes/merged regions are explicitly counted as
unsupported. Existing tracking, safety and position budgets remain; expanded
partial regions recompute their range-dependent error and retain the larger
budget. Old-region results must first reproduce the published diagnostic flags.
The output files `body_envelope_audit.json` and `body_envelope_audit_frames.json`
are conditional plane-budget diagnostics, never swept-body or flight authority.
No online parameters or planner messages are changed by this tool.

The body audit also emits a source-matched error ledger. Full rectangles must
reproduce the reviewed 0.08 m detector base plus RMS, translation, range/rotation
and numerical terms. Partial regions retain their local error and all model
height intersections; the ledger does not establish ground-truth error bounds.

## Candidate acceleration and ideal tilt

```bash
python3 -s tools/test_candidate_dynamics.py
python3 -s tools/audit_candidate_dynamics.py REPLAY_DIRECTORY
```

Seven tests cover physical derivative scaling, interior extrema, invalid upright
thrust, full-sample quintic reconstruction and independent dense sampling.
The audit evaluates numerical polynomial extrema across each whole piece and
reports crossing-knot values separately. Its no-drag, world-Z-up gravity model
is explicit in the source and output. Ideal tilt is not measured flight attitude,
tracking performance or an allowable limit. It does not grant collision clearance.
The JSON report is `candidate_dynamics_audit.json`, with per-source details in
`candidate_dynamics_audit_frames.json`. No ROS graph or flight commands are used.

## Offline bounded time reallocation

Build the non-installed `offline_minco_resolve` target after reconfiguring CMake.
It is a bounded stdin/stdout harness around the actual C++ MINCO backend, with
no ROS node or flight publishers. Then run:

```bash
python3 -s tools/test_retime_candidates.py PATH_TO/offline_minco_resolve
python3 -s tools/retime_candidates.py REPLAY_DIRECTORY PATH_TO/offline_minco_resolve \
  --maximum-acceleration 3 --maximum-ideal-tilt-deg 15
```

The limits above are explicit experimental mathematical policy, not vehicle
calibration. Five terminal-time options are tried first; only unresolved cases
try three additional approach-time multipliers. All candidates are re-solved at
their original start velocity, fixed waypoint/stop positions and zero boundary
accelerations. Original curves must reproduce before any variant is evaluated.
Whole-curve nominal gate-plane contacts are rechecked. Selection is first passing
in the documented search order, not a global time optimum or collision clearance.

Outputs `retiming_audit.json` and `retiming_audit_frames.json` contain detached
offline diagnostics and selected position samples, not executable ROS messages.
The original trajectory ID is never attached to altered geometry. Position-error
and body/attitude/free-space clearance limitations remain explicitly unresolved.

## Conditional whole-body gate-plane interval envelope

```bash
python3 -s tools/test_swept_gate_envelope.py
python3 -s tools/audit_swept_gate_replay.py DATASET_ROOT rectangle_score_0p4x \
  --attitude-error-deg 0 --gate-half-thickness-m 0
```

Run after the retiming audit. Both scenario arguments are explicit: zero thickness
means a gate-plane model; zero attitude error means ideal reference tracking,
not measured controller behavior. A 5-degree sensitivity run uses the same command
with `--attitude-error-deg 5`. Neither establishes an actual uncertainty bound.

The checker encloses position and attitude over recursively subdivided time
intervals and requires the entire 400 × 400 × 200 mm body projection to fit while
it may overlap the modeled gate slab. It uses Bernstein position/derivative hulls
and a constant-heading ideal-attitude angular-rate bound, with numeric guards.
This is a conservative sufficient condition evaluated in floating point, not
formal directed-rounding certification; failure is not proof of collision.
Work/resolution exhaustion stays unresolved. Rectangles retain all partial height
hypotheses; circles use their conservative recovered 32-gon. Merged inverse
geometry is explicitly unsupported. Existing position/error budgets stay applied.

Seven tests include a rear-body counterexample where center passage alone looks
acceptable. Results are `swept_gate_ANGLEdeg_THICKNESSm.json` and `*_frames.json`.
All outputs remain detached diagnostics with no flight or path-clearance authority.

## Joint conditional time selection

```bash
python3 -s tools/test_joint_gate_search.py
python3 -s tools/joint_gate_candidate_search.py DATASET_ROOT rectangle_score_0p4x \
  PATH_TO/offline_minco_resolve --maximum-acceleration 3 --maximum-ideal-tilt-deg 15 \
  --attitude-error-deg 5 --gate-half-thickness-m 0
```

Use the matching prior swept-gate audit as a regression baseline. The search
shares `RecordedGateEnvelopes` with that audit and continues past candidates
that satisfy dynamics but fail the whole-body condition. Only `enclosed`, with
all dynamic/nominal contact conditions satisfied, can be selected. Missing or
empty contact records and unresolved interval work never pass.

The bounded search order preserves approach times first; remaining cases may
extend the approach as documented. This is a one-gate recorded-data prototype,
not validated multi-gate online planning or a globally fastest route. Outputs
`joint_gate_search_ANGLEdeg_THICKNESSm.json` / `*_frames.json` are detached
conditional diagnostics. General algorithms and synthetic tests do not establish
cross-dataset or real-flight robustness; keep independent validation separate
from repeated improvement on this same bag.

## Pre-gate alignment fallback

```bash
python3 -s tools/test_alignment_gate_search.py PATH_TO/offline_minco_resolve
python3 -s tools/alignment_gate_candidate_search.py DATASET_ROOT rectangle_score_0p4x \
  PATH_TO/offline_minco_resolve --baseline-tag 5deg_0m
```

Requires the matching joint-search report and frame results. Rechecks retained
choices, then tries up to 36 options for each unresolved one-gate source. An
inserted waypoint lies 0.65, 0.5 or 0.35 m before the original crossing point along
the source-facing gate normal, strictly ahead of the initial position in normal
distance. Initial velocity, original crossing point and final stop are retained.
Options are ordered by crossing time then total time. An anchor constrains
position only; whole-curve dynamics and whole-body checks still decide acceptance.

The added knot is explicitly distinguished from the gate knot. This prevents
evaluating gate tilt at the alignment point. Body and error assumptions are read
unchanged from the baseline policy. Outputs `alignment_gate_search_TAG.json` and
`*_frames.json` are detached offline diagnostics; they do not authorize crossing
or check unseen obstacles along the approach. No online nodes are changed.

## Measured body versus discretionary padding

```bash
python3 -s tools/audit_body_padding_replay.py DATASET_ROOT rectangle_score_0p4x
```

Requires the preceding alignment and retiming reports. Holds each comparison
path fixed: uses the alignment selection when present, otherwise the prior
time-only selection. Compares the measured 330 x 330 x 150 mm box with per-side
body-frame padding of (35,35,25), (35,35,0), and (0,0,0) mm. All other margins
and the 5-degree attitude scenario remain unchanged. These paths are reconstructed
planner candidates, not the vehicle's recorded flown trajectory.

`check_gate_envelope` now accepts explicit `body_dimensions_m` and
`body_padding_m`; defaults preserve the prior expanded box. The replay checks
that measured dimensions plus old padding exactly recover all baseline decisions.
Outputs `body_padding_audit.json` / `*_frames.json` are accounting diagnostics.
Removing padding for a comparison does not adopt a new flight parameter set.

## Recorded flown crossings and budget accounting

```bash
python3 -s tools/test_recorded_crossing_audit.py
python3 -s tools/audit_recorded_crossings.py DATASET_ROOT rectangle_score_0p4x
```

Uses original VIO positions/attitudes and mission crossing windows, not planner
candidate curves. Full single-source rectangular planes are paired by recorded
target epoch and a unique forward plane crossing. Multiple historical planes
describe the same two physical events; they are retrospective comparisons, not
fresh online evidence or independent flights. Source age is reported explicitly.

Center crossing uses linear position interpolation and SLERP. Body/plane overlap
is also checked at recorded samples, retaining one second beyond each command
window to cover the rear body with error padding. Truncation and maximum sample
gap remain visible. The assumed opening dimensions and all model limitations
remain; no continuous clearance is asserted. Output `recorded_crossing_audit.json`
and `*_frames.json` separate measured geometry, position budgets, attitude scenario
and the expanded body box on the identical recorded trajectory.

## Directional normal position uncertainty

`check_gate_envelope` accepts `extra_normal_position_error_m` separately from
its unchanged edge error budget. Omission exactly preserves the previous model.
For complete single-source gates, `RecordedGateEnvelopes.context_for` can replace
the rotation-only part of normal uncertainty with its spherical-cap projection;
the original rotation angle, base/RMS/translation terms and all edge margins stay.
Partial-source uncertainty remains unchanged.

```bash
python3 -s tools/test_directional_rotation_error.py
python3 -s tools/audit_body_padding_replay.py DATASET_ROOT rectangle_score_0p4x \
  --directional-normal-error
python3 -s tools/alignment_gate_candidate_search.py DATASET_ROOT rectangle_score_0p4x \
  PATH_TO/offline_minco_resolve --directional-normal-error
```

Both require their existing nondirectional reports as regression references.
They write separate `directional_normal_*` reports and verify that previously
enclosed source cases are retained. This is a tighter directional calculation
under the same nominal-plane assumptions, not an uncertainty calibration or an
online activation. See the directional-normal-budget baseline report for derivation.

## Causal full-rectangle center constraints

```bash
python3 -s tools/test_center_history.py
python3 -s tools/causal_center_candidate_search.py DATASET_ROOT rectangle_score_0p4x \
  PATH_TO/offline_minco_resolve
```

Requires the complete event replay and directional-normal alignment baseline.
Intersects past center-ball projections for the same epoch/track/model within
0.3 seconds (at most ten sources). Missing and pending inputs do not emit output
or refresh history age. Ambiguous/invalid/stale states discard history. Every
derived candidate requires a new accepted full-rectangle observation.

The midpoint of the common in-plane intervals becomes a detached reference for
actual MINCO re-solving. The whole-body checker accepts `edge_position_errors_m`
in polygon edge order; omission preserves scalar erosion. The original source
error radii are unchanged. Static geometry, correct association, and validity of
all source bounds remain assumptions; intersecting projection intervals does not
prove the balls have a nonempty common intersection.

Outputs `causal_center_search*.json` preserve prior selected candidates and record
causal source frames, ages and derived errors. This offline experiment does not
publish flight trajectories or modify online perception/control. See the
causal-center-constraints baseline report for the small observed gain and limits.

## Current-frame scan coverage without changing legacy tracking

The detector's optional `full_frame_batch_every_frame` parameter defaults to
false. When enabled with circle detection, existing full-image dual-shape scans
are reused. ROI or single-shape tracking passes receive one supplemental scan of
the same depth image for the typed batch, using the existing full-frame detector
configuration. Legacy detections/tracker inputs stay on their original schedule.
Supplement failure suppresses that batch, never relabeling ROI evidence as a
complete scene. No new ROS node or detection algorithm is introduced.

```bash
# Use the isolated replay environment (ROS_DOMAIN_ID=183, ROS_LOCALHOST_ONLY=1).
python3 -s tools/replay_unified_passage.py DATASET_ROOT .4 supplemental_full_batch_0p4x \
  --perception-prefix PATH_TO/racing_perception_cpp --full-frame-batch-every-frame
python3 -s tools/compare_scan_schedule_replay.py BASELINE_RUN CANDIDATE_RUN \
  --require-legacy-identical
```

The comparison requires exact image identity, unchanged non-scheduling settings,
all legacy booleans identical and every existing full dual-shape batch identical.
It reports candidate gaps, gains/losses and local logged processing costs. Its
candidate counts are source planning availability, not whole-body gate enclosure.
`--lookahead-detection-divisor 1` is also available for a separate scheduling
experiment, but changes legacy detection behavior and is not equivalent to the
supplement. Neither option changes saved hardware configuration.

After running the same retiming, swept-envelope, joint/alignment, directional and
causal-center tools on each run, compare the final enclosed source sets with:

```bash
python3 -s tools/compare_enclosed_search_replays.py BASELINE_RUN CANDIDATE_RUN
```

This requires identical reported body/dynamics/history policies and checks source
identity, result counts and selected conditional checks. It separates new source
frames from gains/failures on shared frames and prior selections that were not
published in the current replay. `enclosed_search_comparison.json` includes per
target pass gaps; a higher overall count alone does not establish earlier passage
or improved rectangular-gate planning.
