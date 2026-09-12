# IR supplemental next-gate integration — 2026-09-12

Local implementation on top of controller 28c8e38. Not deployed to NUC and not
flight-validated. Existing evaluated IR tools are imported unchanged from
4256926 in a separate commit; the subsequent diff is the integration.

## Actual data path

`IR + exact-source compressed depth -> ros_ir_preview -> candidates`

`original production GateDetectionArray + candidates -> ros_preview_join -> preview_detections`

The controller's optional `planner_supplemental_detections_topic` selects the
joined stream ONLY when the next expected gate is a circle. All other shapes
use the original detector subscription; no join wait is added to square gates.
Empty parameter disables the integration. The original selected-target guidance
and partial-passage producer are unchanged. No new arming or command producer.

The IR candidate producer emits only complete measured-depth circles with
consistent angular radius and quality/geometry confidence >= 0.6. It uses the
production `try_make_gate_detection`, including measured radius, normal, plane
RMS and configured nominal opening. IR proposal tags/nominal dimensions never
become measured geometry. Its array is explicitly an incomplete positive subset;
it must not be connected directly to the mission detection input.

The independent join holds an original frame for at most a 20 ms evidence-arrival
budget, with a 2 ms polling timer. Executor scheduling can delay delivery; late
supplements cannot beat an overdue timer. Input/output camera age is bounded by
150 ms. Frames already 140 ms old stop waiting. Exact timestamp AND optical frame
are required. At most 8 pending frames per stream, at most 32 output detections.
Each original frame is delivered once per clock/reset generation, in source order.
Original geometry, source time/index, ROI and status are preserved. Nearby fits
within 35 cm of ANY baseline shape are discarded; supplements deduplicate at
25 cm. Unknown/truncated/insufficient-depth baseline batches are passed through
unchanged and are never converted into negative or complete evidence. Missing
or invalid IR falls back to the original batch. Epoch/reset/clock changes discard
pending evidence. IR requires an observed epoch and five reset counters.

The launcher keeps the independent join running baseline-only if the IR producer
exits. A join-process failure still interrupts the circle preview stream; it is
not claimed to provide process-level failover inside the controller.

## Verification and measured limits

- Controller: Release build, 352 C++ tests / 11 CTest targets passed.
- IR tools: 36 C++ tests / 4 CTest targets, including 8 new join tests.
- Python: 51 tests, including producer-exit baseline-join supervision.
- Local 1x ROS replay of 300 real source-paired IR/depth images: the production
  depth detector, IR producer and independent join ran together. All 300 original
  batches arrived through the join; zero duplicates or lost original batches.
  Four frames (227, 239, 258, 259) gained a circle. All untouched message fields
  were equal, and baseline geometry prefixes were preserved. Max observed
  camera-source-to-output age was 58.03 ms, including the fixture's initial 30 ms
  source age. This is WSL runtime, not NUC+VIO load.
- Actual controller ROS interface fixture: a synthetic next circle existed ONLY
  in the supplemental stream. The controller adopted the remembered handoff and
  completed two gates with an ideal reference follower; all flight-command
  outputs were remapped to isolated test topics, no automatic arm command.
- Separate fixture: supplementation configured, next gate rectangle, no join
  process present. Original stream still completed the handoff/two gates.
- Production tracker fed actual DDS-delivered detection geometry and observed
  delivery ages: candidate sample 262 -> 243 (0.637 s earlier), confirmation
  sample 267 -> 264 (0.099 s earlier). Reference comes from the historical
  published gate-2 hint, yaw from nearby PX4 telemetry, and camera offset is
  assumed 31.627 ms. Baseline and combined comparisons use the SAME join delivery
  times to isolate information gain, so these are not net flight-time savings.

The real depth node maintains its own frame history, so it already detected
circles at 242/245/260/261 that the earlier stateless baseline did not report.
These were retained rather than counted again as four additional IR gains.

DSH completed a static review of the first join draft. Its three alleged faults
were checked, not adopted blindly: stale/cap dropping is intentional, drain can
emit multiple ordered frames, and the clock-rewind example supplied a future
stamp that validation rejects. Independent parent tests exposed and fixed two
actual cases: late supplement before an overdue timer, and a near-expired
baseline being held until stale. The initial ROS harness also needed compatible
best-effort QoS; equality checks use ROS fields, not non-semantic CDR padding.

## Square-gate audit

This same 300-frame window spans the first/second gates and transition toward the
circle. The IR ROI depth fitter produced 559 square fits: 527 partial and 32
complete fits (29 unique frames). All 32 complete, quality>=0.6 fits corresponded
to baseline geometry; none created a novel full square or upgraded a nearby
partial/low-quality baseline square to a complete strong square. Thus this
particular crop-and-refit method has no demonstrated added full-square evidence
in this window. It does NOT prove IR cannot help squares elsewhere.

A useful next square experiment should combine current IR edge/side information
with depth and an established target, retaining side identity and center/plane
uncertainty. A local partial fit must not silently become a new full gate center.
That partial-square fusion is NOT implemented by this change.

## Build and opt-in runtime

Use the current controller source plus the verified perception headers at
`/home/lenovo/uav/worktrees/perception-gate-continuity` (f52df6f). The planner
worktree's older perception sources are not the detector build input. The pure
IR proposal header is consumed from the pinned teammate snapshot
`/home/lenovo/uav/reference_repos/nuc-latest-9fa3535-20260911/src/uav_perception/include`.

Build tools with `BUILD_ROS_IR_PREVIEW=ON`, `TEAMMATE_INCLUDE`, `RACING_INCLUDE`,
and `PLANNER_SOURCE_ROOT` supplied. Successful build directories:
`/tmp/ir-preview-integration-build-0912` and `/tmp/ir-preview-control-build-0912`.

Start the validated image producer/join using `launch_ir_preview.py` with
`--mode live --planner-candidates --join-binary <ros_preview_join>` and the
verified raw-backed grid evidence JSON. Set the mission launch argument
`planner_supplemental_detections_topic:=/perception/gates/preview_detections`.
Preserve actual course nominal circle opening; the launcher exposes
`--nominal-circle-opening-radius-m`. Launch does not arm/start a mission.
Record the original detections, joined preview detections, IR candidates/evidence,
mission forward queue, target epoch and reset counters together for comparison.

Before a flight trial, deployment still needs a fresh device/grid check and a
NUC camera+VIO+recording load run to measure throughput and latency. Current
flight speed/acceleration settings are unchanged.

Reproduction scripts: `verify_ros_preview_join.py` (isolated domain 179),
`analyze_join_tracker.py` (conditional recorded pose/reference), and
`verify_ir_mission_handoff.py` (isolated domain 199, plus `--rectangle-bypass`).
Raw local artifacts: `/tmp/ir-preview-integration-0912`; checked summary and
artifact SHA256 values are in `ir_preview_integration_20260912.json`.
