> Current opt-in planning integration is documented in
> [IR preview integration](../../docs/ir_preview_integration_20260912.md).
> The offline/diagnostic-only descriptions below describe the original experiments;
> default launch remains diagnostic-only, and planner use requires explicit enablement.

# Offline IR proposal adapter

This standalone experiment uses the teammate's IR candidate extractor to propose at most four depth ROIs, then runs our existing measured-depth geometry fitter. It does not publish ROS messages or change flight code. An Obstacle here is a geometric hypothesis, not confirmation of target identity, free opening, or crossing authorization.

Inputs must be rectified IR8/depth16 millimetres on a caller-verified common pixel grid, with finite nonnegative source times, finite positive focal lengths, and matching image dimensions. Default source-time tolerance is 40 ms, an experimental configuration rather than a motion-independent guarantee. Registration defaults to false. Up to three primary ROIs plus one exploration ROI are selected; the exploration index uses frame_id modulo remaining candidates. A caller must use consecutive processing ordinals for fair rotation; arbitrary dropped/subsampled source IDs do not guarantee fairness. Source timestamps and source_frame_id retain provenance separately. This stateless tool does not enforce temporal freshness or ordering across calls.

ROI origins are aligned to the original depth subsampling lattice. Cropping shifts cx/cy without resampling; fitted geometry remains in the original optical frame. Duplicate ROI boxes are suppressed at IoU >= 0.55. This is not physical-object deduplication: separate ROIs can fit the same gate. By default only the IR-proposed shape is attempted. The explicit --arbitrate-shapes replay option enables both depth shape fitters inside each ROI; the original proposal tag and fitted obstacle kind remain separate. The teammate's nominal-size / optical-axis depth fusion function is never called. Missing depth produces no fitted geometry.

## Build and test

Dependencies: C++17, CMake >=3.20, OpenCV4 core/imgproc/imgcodecs, Eigen3, GTest. No ROS build is required. External headers are referenced in place, not copied. Snapshot provenance is in provenance.json.

```sh
cmake -S tools/ir_proposal_eval -B /tmp/ir-roi-parent-build-0911 -DCMAKE_BUILD_TYPE=Release \
  -DTEAMMATE_INCLUDE=/home/lenovo/uav/reference_repos/nuc-latest-9fa3535-20260911/src/uav_perception/include \
  -DRACING_INCLUDE=$PWD/ros2_ws/src/racing_perception_cpp/include
cmake --build /tmp/ir-roi-parent-build-0911 -j2
ctest --test-dir /tmp/ir-roi-parent-build-0911 --output-on-failure
```

DSH authored the initial adapter and 10 tests. Its sandbox could not execute WSL, so its own report claimed no C++ build. Codex independently compiled and ran the real C++ tests on WSL, then added and fixed invalid configuration admission and crop sampling-grid regressions. Final result: 14 tests pass, including recovery of a measured circular ring despite an intentionally incorrect rectangular IR label. The positive synthetic test requires a nonempty real detector fit; the zero-depth case requires real IR proposals and zero fits. This verifies synthetic software behavior, not flight performance or camera calibration. An existing upstream unused-variable compiler warning remains in square_frame_geometry.hpp.

## Source-paired sample replay

The local sample is analysis_outputs/source_paired_frames, with 30 source-matched exposures from the Sep 10 bag. Images are not committed. replay.py subtracts the integer nanosecond origin before converting to seconds. The runner is deliberately specific to this recorded 848x480 depth calibration and the documented detector configuration; it does not replay ROS tracker/controller state. Both baseline shapes are enabled. Depth geometry is evaluated to 4.5 m at stride 6, score .18, 25 minimum cluster points, expected square opening 1.2 x .7 m, aspect log error .25, outer scale 1.1. Other detector fields retain f52df6f defaults.

```sh
python3 -s tools/ir_proposal_eval/replay.py /tmp/ir-roi-parent-build-0911/replay \
  analysis_outputs/source_paired_frames analysis_outputs/replay_verified.json
# Explicit conditional analysis; this does not verify pixel registration:
python3 -s tools/ir_proposal_eval/replay.py /tmp/ir-roi-parent-build-0911/replay \
  analysis_outputs/source_paired_frames analysis_outputs/replay_conditional.json \
  --assume-equal-pixel-grid
```

The recording lacks IR CameraInfo. Default replay correctly refuses all 30 IR/depth inputs before proposing anything. Conditional equal-pixel-grid replay after the lattice correction gives:

| Metric (frames with at least one result) | Full-depth baseline | IR ROI |
| --- | ---: | ---: |
| Any geometry, including partial | 30 | 24 |
| Nonpartial geometry | 8 | 3 |
| Geometry within horizontal +/-20 degrees | 22 | 20 |
| Nonpartial geometry within that angle | 7 | 3 |

All 30 frames had IR proposals; 117 ROIs were attempted. IR ROI supplied front-facing partial hypotheses in source sample indices 250 and 260 where baseline lacked a front-facing result. No new nonpartial frame was recovered beyond baseline. Median measured call durations were about 4.50 ms baseline and 6.37 ms adapter on this WSL run, with one OpenCV thread and image decoding excluded. This is neither a NUC load benchmark nor recognition accuracy: there are no verified next-gate labels. Some baseline nonempty frames contain only off-axis or partial geometry, explaining why nonempty counts must not be compared to the flight node's accepted target messages.

The lattice correction restored the complete square fit in sample 40, but reduced aggregate partial-fit counts. ROI shape labels also suppress circle fitting on several samples where baseline fits a circle. These are reasons to preserve full-frame geometry and treat proposals as optional supplemental evidence. Do not loosen passage requirements or deploy this isolated branch based on these counts.

## Shape-arbitration comparison

Append --arbitrate-shapes to the conditional replay command. This optional mode uses our original cluster-level square/circle arbitration. On the same 30 frames it produced geometry in 24 frames, nonpartial geometry in 8 (versus 3 under IR-label restriction), and nonpartial front-facing geometry in 8 (versus 3). Median times were about 6.34 ms adapter and 4.39 ms full frame in that run. Timings are illustrative single-run measurements.

Nonpartial ROI results occur at sample indices 20 and 260 where full frame has no nonpartial geometry. They are not two proven improvements: sample 20 has a prominent foreground square frame in the IR image; the ROI-only circle is at 1.489 m, essentially the same depth/center as the baseline square at 1.486 m. This is evidence of a crop-induced square/circle conflict and a likely false circular fit. Sample 260 visibly contains a centered circular gate, and the ROI circle at 1.861 m is consistent with that scene; calibration and target labels are still not independently verified. Samples 270/280/290 recover circle hypotheses that a rectangular proposal label previously suppressed. These findings argue for optional ROI supplementation with full-frame shape consistency, not replacing the baseline or blindly enabling both shapes.

Next bounded work: validate current IR/depth projection, preserve full-frame output and shape-conflict evidence, and associate supplemental fits with existing target identity/continuation context. Confirm target correctness and available compute under VIO before connecting this channel to control. See REPLAY_EVIDENCE.md for the old receipt-time pairing problem.


The next review expands to 300 source-paired frames and adds full-frame conflict checks; see [SUPPLEMENTAL_FINDINGS.md](SUPPLEMENTAL_FINDINGS.md). Its dataset/results are separate from the 30-frame comparison above.

The device-specific grid evidence and replay shadow exporter are now available; see [GRID_AND_SHADOW_FINDINGS.md](GRID_AND_SHADOW_FINDINGS.md). Earlier conditional results above are retained as history.

Production tracker replay and review disposition: [PREVIEW_TRACKER_FINDINGS.md](PREVIEW_TRACKER_FINDINGS.md).

ROS image producer, launch contract and integration checks: [ROS_RUNTIME_PREVIEW.md](ROS_RUNTIME_PREVIEW.md).
