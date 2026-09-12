# Supplemental geometry review — 2026-09-11

This is an offline implementation and replay result, based on perception f52df6f and teammate snapshot 9fa3535 plus working changes. Flight controller remains 4f708fa. No ROS subscription, camera stream, NUC source, flight parameter or flight process was changed.

## What changed

- Added a C++ proximity classifier that preserves full-frame output, marks same-shape nearby fits as possible duplicates, and gives opposite-shape conflicts priority. Every classification retains matching baseline indices. Novel means unverified, not accepted identity or clearance.
- Exported the existing depth detector's independent angular-radius consistency flag; no ring fitting threshold was changed.
- Expanded source-paired data from 30 sampled frames to all 300 IR frames in receipt-relative [89.5,99.5) seconds of gate_alignment_20260910_203046_857612. All 300 selected depth source timestamps match exactly. The extraction tool reads SQLite in read-only mode and streams an archive; it does not start the camera.
- DSH implemented an independent Python classifier/audit. Codex ran the real files, corrected its aggregate-only radius summary, rejected ambiguous partial flags, and replaced an overflow-prone distance calculation. DSH could read UNC files through its harness but its child processes could not parse the whole UNC replay, so its original report manually transcribed only two frames. Codex subsequently parsed and cross-checked the complete 300-frame output.

## Verification

23 C++ test cases and 16 Python tests pass. For 648 ROI fits at three association radii, all 1,944 C++/Python decisions agree. This verifies the implementations agree; it does not establish target identity. Default replay rejects all 300 pairs because the bag has no IR CameraInfo, hence rectified pixel registration is not independently proven.

Under an explicit equal-pixel-grid assumption:

| Association radius | Possible duplicate fits | Shape-conflict fits | Novel unverified fits |
| --- | ---: | ---: | ---: |
| 0.15 m | 288 | 4 | 356 |
| 0.25 m | 345 | 5 | 298 |
| 0.35 m | 376 | 13 | 259 |

These radii are a sensitivity sweep, not tuned physical identity bounds. In particular, distance alone fails when cropping shifts a square-frame fit toward one post. Several false circles remain novel at small radii. Sample20 conflicts at every radius; sample44 includes a likely false circle farther from the baseline's partial post centers. Do not promote novel to usable solely because it has no nearby baseline match.

Requiring the detector's existing independent angular-radius evidence leaves the same eight novel circle frames at all three radii: **227,239,242,245,258,259,260,261**. Manually checked foreground-square examples 16,20,44,60,61,145 have no independent angular-radius support. This is evidence for a better supplemental-candidate criterion on this clip, not a measured false-positive rate or a guarantee on other courses. Sample227 and260 images visibly show the forward circular gate; pixel calibration and world-frame identity remain unverified.

Full-frame independent circular evidence occurs in 38 frames, beginning at262. Preserving these and adding the eight candidates gives 46 frames. The first supplemental evidence at227 precedes full frame by **1.167154 s**, but it is intermittent. The final uninterrupted evidence sequence starts at258 instead of262, only **0.133388 s** earlier. First sighting lead must not be reported as flight time saved or continuous tracking improvement of 1.17 seconds.

## Actual planning integration boundary

The existing controller already has a general rectangle/circle preview path:
- offboard_mission_node.cpp:594 subscribes to GateDetectionArray; lines598–603 require a genuine full-frame, nontruncated evaluated batch and queue its source timestamp/epoch/frame generation.
- drain_forward_gate_frames at981 transforms observations using the pose at source time, filters the expected next shape, then calls MissionController::observe_forward_gates.
- mission_controller.cpp:2139 chooses the next shape from the configured task sequence; observe_forward_gates at2145 feeds ForwardGatePreviewTracker.
- forward_gate_preview_tracker.cpp rejects stale (>0.15 s), ambiguous, wrong-shape, partial or low-quality (<0.6) frames. Two tightly consistent views can form an approach candidate; confirmation needs at least four samples and a 0.2 s tight or0.4 s ordinary time span. Its outputs do not manufacture opening/error certificates.

Therefore an online supplement should extend the existing preview evidence, retaining source timestamps, optical frame transforms, mission epoch and target identity. It should not replace the selected gate or add a second mission state machine. Multiple ROI fits for one physical gate must be merged before this tracker; otherwise its ambiguity check clears evidence. A cropped ROI batch cannot simply be relabeled full-frame. The current interface lacks per-fit IR provenance and the independent circle-support bit, so the producer must preserve these in diagnostic output before considering a control-facing batch change. Camera projection validation, full-frame preservation, uncertainty/identity reconciliation and a VIO-concurrent NUC workload test remain prerequisites for live evaluation.

The older observe_next_gate_hint selected-guidance helper is deliberately restricted to the first rectangle-to-rectangle transition; it is separate from the general batch preview path. Extending only that older helper would miss the existing rectangle/circle machinery.

## Reproduction

Use the README build command. After rebuilding:

```sh
ctest --test-dir /tmp/ir-roi-parent-build-0911 --output-on-failure
python3 -s -m unittest discover -s tools/ir_proposal_eval -p 'test_supplemental_audit.py' -v
python3 -s tools/ir_proposal_eval/replay.py /tmp/ir-roi-parent-build-0911/replay \
  analysis_outputs/source_paired_frames_300 analysis_outputs/replay_arbitrated_300.json \
  --assume-equal-pixel-grid --arbitrate-shapes
python3 -s tools/ir_proposal_eval/verify_supplemental_replay.py \
  analysis_outputs/replay_arbitrated_300.json analysis_outputs/supplemental_validation_300.json
```

Raw images and detailed JSON outputs are local untracked analysis artifacts. supplemental_validation.json records the compact results and source-output SHA-256. A 300-frame single clip is not a robustness benchmark across flights.
