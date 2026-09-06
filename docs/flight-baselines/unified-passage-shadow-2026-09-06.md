# Unified passage shadow acceptance — 2026-09-06

Follow-up: the low-confidence hold described below is resolved by the shared
four-bar scoring correction. See
[rectangle-score-and-curve-audit-2026-09-06.md](rectangle-score-and-curve-audit-2026-09-06.md)
for the later exact-source comparison and whole-curve plane-contact diagnostics.
The original measurements below remain the baseline; clearance is still unproven.

The full/partial shadow planning split is replaced by one optional pipeline:
source-image join → event-time VIO transform → common passage evidence → obstacle
identity/history store → one MINCO builder. Complete and partial detector producers
remain evidence sources. They no longer own separate confirmation or planning
histories in this path. No hardware launch, PX4 output or old controller was changed.

## Verified behavior

- The same partial → complete → partial obstacle retains one ID and increments
  support once per image. Same-image complete and partial products merge before
  confirmation. Metadata still identifies the contributing evidence and unknown
  error bounds.
- One to three currently observed, confirmed gates form one ordered local prefix
  and use the same MINCO entry. The synthetic actual-node test checks 65, 97 and
  129 samples, respectively, including every crossing knot. The recording itself
  supports only single-gate prefixes; it does not validate real multigate flight.
- Missing active geometry does not select the next gate. Unconfirmed intermediate
  geometry prevents extending the prefix through it. Old queued geometry cannot
  override a newer absence, even when VIO arrives late.
- Duplicated sources, wrong stamp pairing, nearby conflicting hypotheses, stale
  input, queue overflow, mission reset, invalid/changed expected shape, and clock
  rollback withdraw output. Invalid expected shapes remain blocked until a valid
  shape message arrives. Late subscribers see cleared output after expiry.
- The node defaults disabled, has no sensor subscriptions while disabled, and
  never publishes PX4 trajectory commands. Parameter changes require a restart.

Validation: all 17 CTest targets pass, including common-store, conversion and
unified-MINCO tests. The actual ROS node runtime script passes all positive and
negative cases above. Geometry in recorded candidates is independently rebuilt
from the source detections, camera extrinsics and interpolated recorded VIO using
SciPy, rather than trusting the node's own conversion output.

## Recorded results

Dataset root on this workstation:
`/home/lenovo/uav/2026-autonomous-uav-racing/analysis_outputs/real_passage_replay_20260905`.
Accepted run: `unified_pipeline_paced_0p4x`; baseline: `unified_region_0p4x`.

The run replays 13,633 recorded events, including all 2,938 distinct depth images
from bag time 267–365 s. The 2,938 public detection messages and each of the three
old-controller Boolean sequences are exactly identical to the baseline, including
quality and geometry fields. There are 885 distinct-source conditional candidates:
536 complete-only, 348 partial-only, and one same-image merged candidate. All 885
pass independent source, nominal geometry, crossing-knot and positional-error
diagnostic checks. Each mission epoch retains one target ID.

The positional diagnostic is empty for 866 candidates and nonempty for 19;
nonempty here still does not certify orientation bounds or swept-path clearance.

| Mission epoch | Target ID | Candidate images | First / last source time, s |
| --- | --- | --- | --- |
| 0 | 1 | 246 | 270.989648406 / 289.400509490 |
| 1 | 5 | 218 | 291.801925506 / 306.210490691 |
| 2 | 7 | 119 | 307.944869598 / 316.216443816 |
| 3 | 11 | 302 | 336.828702850 / 362.777493621 |

At the first partial-to-complete transition, the last partial candidate remains
at 276.092674285 s, and the unified complete candidate begins at 276.526257049 s:
the source-time gap is 0.433582764 s, compared with 3.035135010 s for the previous
two-path baseline. There is a real unsupported gap, so support correctly restarts
at four samples; only identity survives it. In epoch 1, frames 975 → 976 → 977
change partial → complete → partial at approximately 33.35 ms per image while
keeping ID 5 and the saturated 64-sample history. Frame 989 carries both products
but still contributes only one image event.

These are candidate-availability measurements, not flight-time improvements.
The old controller has not been flown or timed with this change. The unified
conditional admission rules differ from the legacy preview's retained-history
rules, so candidate totals are not a direct speed or safety comparison.

## Remaining causes of waiting and physical limits

Epoch 1 still has a 5.670069580 s gap between the complete candidate at
300.340304412 s and the partial candidate at 306.010373992 s. Source inspection
shows the intervening complete rectangular detections are geometrically close
to the same gate (sampled center deviations about 0.07–0.08 m) but have qualities
around 0.37–0.42, below the current 0.5 support threshold. The unified store marks
these as seen, but does not confirm or plan from their weak geometry. This is an
explicit confidence-admission hold, not a remaining full/partial planner handoff.
The older preview emitted candidates through much of this interval under its
different retained-history policy. Unification alone does not solve this gap;
do not lower the score threshold solely to recreate the old candidate count.

The candidate polygon is a conditional nominal plane region. In the recorded
partial case its narrow dimension is only about 0.02 m after the assumed body and
local margins. Previously measured extra world-transform diagnostic budgets of
roughly 0.053–0.073 m empty that region. Missing normal/in-plane uncertainty bounds
remain negative, and actual course dimensions are still unknown. One shared VIO
transform makes the evidence consistent; it does not remove physical uncertainty.

All outputs therefore remain `candidate_only=true`, `shadow_only=true`,
`path_clearance_checked=false`, and `crossing_authorized=false`. No claim of
collision-free passage, real multigate flight, or flight readiness follows from
these checks. Gate dimensions, cloth/rod perturbation campaigns, hardware
deployment and flight were outside this authorized offline acceptance.

## Reproduction and audit

See `ros2_ws/src/racing_planning_ros/tools/README.partial-passage.md` for executable,
config and commands. The committed replay tool starts the two detector producers
and only the unified shadow planner. It preserves source timestamps and recorded
event order; host pauses shift wall scheduling instead of causing catch-up bursts
through the detector's steady-time rate limiter.

Accepted replay took 246.373 s at nominal 0.4×, with 0.515 s total wall-schedule
shift and maximum observed host lateness 0.158 s. An earlier unpaced run lost eight
detector outputs after a host scheduling pause and was rejected as coverage
evidence. Neither slowed replay establishes real-time throughput.

Audit files in the accepted run:
`replay_transport.json`, `unified_pipeline_verified.json`,
`unified_pipeline_candidates.json`, `unified_plan_replay.json`, and
`unified_passage_shadow_replay.log`. Actual-node synthetic runtime evidence is in
the dataset's `unified_runtime/summary.json` and `node.log`.
