# Source-time preview tracker replay — 2026-09-12

## Result and limits

The existing production C++ ForwardGatePreviewTracker can accumulate the additional IR-assisted circle fits into earlier gate-3 evidence. With a conditional gate-2 reference, source-time PX4 pose interpolation, and 30 ms additional processing delay, the first approach candidate moves from sample 263 to 242 (0.700874142 s earlier), and first confirmation from 268 to 259 (0.297870140 s earlier). This is tracker-level evidence; no mission trajectory generation, handoff adoption or flight-time saving is demonstrated.

The nominal combined candidate remains visible at sampled callbacks 242–257 (about 0.50 s). It is absent at 258, then confirmation is available from 259 to the replay cutoff; the candidate getter returns again at 263. Thus the early candidate is useful preparation evidence, but is not continuously available all the way to confirmation. The recording ended for this diagnostic at the logged gate-3 crossing activation.

All 18 scenarios with 0/30/80 ms additional processing delay produce the same first sample IDs, across offsets of 0 or the source default 31.627365 ms and reference height perturbations of -0.25/0/+0.25 m. All six 160 ms scenarios reject the evidence as stale. This small sensitivity grid does not certify robustness to arbitrary layout, calibration, rotation, latency or association error.

The effective runtime camera-to-IMU offset and adopted active gate reference were not recovered. The reference is explicitly a hypothesis based on the last published gate-2 remembered hint before gate-2 execution; its yaw uses the nearest recorded PX4 heading. It is not relabeled as the actual adopted reference. The source default offset is only one sensitivity scenario. Current/reference xy and yaw are not swept.

## Recorded handoff timeline

Receipt timestamps from the same bag show:

- First-to-second: candidate approach preparing at 1789043541.768892; remembered handoff preparing at 3541.928930; post-gate acquire at 3542.229118; missed_seam rejection at 3542.248994; a new request at 3542.268825; gate-2 handoff execution at 3542.368881. The state interval is about 0.14 s and does not by itself establish a zero-velocity stop.
- Second-to-third: post-gate acquire at 1789043545.549076; candidate approach preparing at 3545.708488, execution at 3545.808422; crossing continuation at 3546.129330. The approximately 0.58 s state interval includes movement and is not all stationary waiting.

The circle supplement addresses the second-to-third observation opportunity. It does not prove an improvement to the first-to-second rectangle transition or fix the missed-seam rejection. That rejection can include an elapsed seam or an invalid mission update interval (production mission_controller.cpp:2255–2257); the status alone does not distinguish these branches.

## Implementation

preview_tracker_replay.cpp links directly against production tracker source and PlannerFrameAdapter headers from the 4f708fa worktree. It does not reimplement the tracking policy. The harness processes recorded local-pose arrivals and camera/depth pair arrivals in time order; local poses are indexed by timestamp_sample, not receipt time. Image readiness includes an explicit added processing delay and waits for a source-time pose bracket to arrive. Five reset counters and invalid local-pose status clear histories. The production adapter rejects gaps over 60 ms.

run_preview_sensitivity.py revalidates the device evidence and source-pair manifest. It preserves baseline fits and adds only the previously audited supplemental circles. It restricts the conditional tracker experiment to the second-to-third interval with epoch=1 and expected shape=circle. It does not run MissionController, its worker, the complete SourceFrameQueue, mission health/activation gates, or real-time processing. Fixed additional delay is a scenario, not a NUC timing measurement. The offline all-shape full-frame baseline is not asserted byte-equal to the live selected-shape ROS detections.

## Independent review disposition

DSH produced an independent report. Several central claims were rejected after source review and direct C++ tests:

- The 150 ms freshness guard applies separately to each incoming observation. Stored observations can still span the configured 0.6 s window; the >=0.4 s confirmation path is reachable.
- Camera optical -Z normals become horizontal facing normals through optical_at; direct world-heading tests on raw optical normals are invalid.
- Candidate averaging changes a copy, not the stored raw sample; the samples_.push_back occurs before the averaging assignment.
- The high-rate sample limit retains the oldest anchor, but the 0.6 s time pruning still applies. It cannot accumulate an unbounded time window.

Five direct C++ contract tests cover the first three corrections, stale-frame rejection and missing-frame expiry. Three Python event tests cover causal pose availability, source/receipt separation and offset handling. The complete standalone suite passes 28 C++ cases and 46 Python cases. No production thresholds were relaxed to accommodate the rejected review claims.

## Reproduction and next integration

Configure the existing standalone build with:

```sh
cmake -S tools/ir_proposal_eval -B /tmp/ir-roi-parent-build-0911 \
  -DPLANNER_SOURCE_ROOT=/home/lenovo/uav/worktrees/three-gate-planner-takeover-20260907
cmake --build /tmp/ir-roi-parent-build-0911 --target preview_tracker_replay test_preview_tracker_contract -j2
python3 -s tools/ir_proposal_eval/run_preview_sensitivity.py \
  /tmp/ir-roi-parent-build-0911/preview_tracker_replay analysis_outputs \
  analysis_outputs/preview_tracker_sensitivity.json
ctest --test-dir /tmp/ir-roi-parent-build-0911 --output-on-failure
python3 -s -m unittest discover -s tools/ir_proposal_eval -p 'test_*.py' -v
```

This uses the existing build's TEAMMATE_INCLUDE and RACING_INCLUDE settings documented in README.md. The compact validation file records input, production source and executable hashes.

Next, introduce supplemental detections through a separate preview-only runtime input, with source stamps, epoch/generation, deduplication and measured processing latency preserved. Record current gate center/heading, effective camera offset, candidate/confirmation transitions, request seam time, worker completion and mission elapsed time. These make the live contribution and missed-seam branch measurable before changing activation scheduling. The present change neither deploys a node nor connects the controller.
