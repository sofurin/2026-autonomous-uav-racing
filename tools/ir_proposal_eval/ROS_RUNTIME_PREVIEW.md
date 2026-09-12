# ROS supplemental image preview — 2026-09-12

## Delivered

A real ROS Humble executable now consumes compressed IR1 and compressedDepth images, validates the depth CameraInfo against the verified device profile, and emits diagnostic geometry on `/ir_supplemental_preview/evidence`. `/ir_supplemental_preview/status` reports calibration validity, pending buffers, discarded inputs and the last rejection even when no evidence is emitted. Neither topic is consumed by the flight controller in this change.

The input decoder uses the recorded JPEG IR and 12-byte-header/PNG uint16 depth format. Pairing requires exact nanosecond source equality, matching the 300 recorded pairs; each input queue holds at most four entries and ROS image QoS holds two. The newest available complete pair is processed, superseded data are discarded, and sources older than 150 ms at arrival/start/end are rejected. Invalid or changed projection and epoch/reset changes clear pending pairs. Backward ROS-clock jumps clear source watermarks and mark the mission epoch unknown until another epoch message arrives.

The existing pure geometry adapter has been renamed from an offline-only result marker to `preview_only`, reflecting its use by both offline replay and this diagnostic node. Its geometry policy is unchanged. The node repeats the audited depth full-frame baseline, supplements only independently measured nonpartial circles that remain novel at all three association radii, and deduplicates nearby supplemental fits. It does not publish a GateDetectionArray, invent opening dimensions, assign a target identity or emit a flight command.

Output JSON schema `ir-preview-v1` carries raw camera source/receipt/start/finish nanoseconds as decimal strings to avoid integer rounding, optical frame, calibration provenance/scope, observed mission epoch and whether it was seen, generation, processing ordinal, baseline geometry and supplemental candidates. `observed_mission_epoch` is transport context, not an assigned next-gate epoch. Processing timing excludes JSON formatting/publication/DDS delivery and is not controller activation timing. The diagnostic baseline runs both shapes and is not a replacement for the existing live selected-shape detector.

## Calibration launcher

`launch_ir_preview.py` reconstructs the normalized evidence from its three raw sibling files through the previously verified DSH-assisted validator. `--mode live` additionally queries the current SDK device and requires its serial/profile/projection/extrinsics to match the recorded configuration before starting the node. A failed query cannot fall back to recorded evidence. The startup SDK check is not continuous hardware identity attestation. The node independently rejects changed depth CameraInfo; live evidence does not invent a missing archived IR CameraInfo.

`--mode recorded_replay` explicitly enables `use_sim_time`; the replay publisher must provide `/clock`. For direct tests, the validated launch parameters are shared through `prepare_parameters`. A hash-shaped manual ROS parameter is not a substitute for running the launcher; the output's registration scope refers to launcher validation. Geometry outputs always carry `control_authority=none`.

## Verification

The executable built on WSL ROS Humble and ran in isolated ROS_DOMAIN_ID=179 with ROS_LOCALHOST_ONLY=1. The real DDS graph processed all 300 recorded image payloads and reproduced all baseline centers/normals/kinds/partial flags and all eight supplemental centers against the earlier JSONL replay. Exact pairing mismatches, stale pairs, changed projection and pairs straddling an epoch change produced no evidence. Fresh data after the epoch change and after a backward clock jump recovered successfully. The graph contained no `/fmu/` topics.

All 28 standalone C++ cases and 50 Python cases passed. DSH independently reviewed the runtime node/launcher; parent review accepted and fixed the replay clock selection, reset watermark, drop accounting, calibration-state churn and parameter numeric types. Missing-output status diagnostics were already added during integration. An initial integration startup race came from sending a single CameraInfo before DDS subscription discovery; the verifier now waits for all endpoints and calibration readiness. The final ROS integration log is separate from the earlier failing run, not relabeled as a pass.

This is ROS runtime validation with recorded inputs on WSL, not NUC flight-load performance, a full MissionController replay, or proof of faster flight. The local metrics and hashes are in ros_runtime_validation.json. The live NUC was rediscovered at 10.123.183.126, matched against its pinned SSH host key, and authenticated as nuc-13. No flight deployment or hardware stream was started.

## Build and checks

```sh
source /opt/ros/humble/setup.bash
cmake -S tools/ir_proposal_eval -B /tmp/ir-roi-parent-build-0911 -DBUILD_ROS_IR_PREVIEW=ON
cmake --build /tmp/ir-roi-parent-build-0911 -j2
ctest --test-dir /tmp/ir-roi-parent-build-0911 --output-on-failure
python3 -s -m unittest discover -s tools/ir_proposal_eval -p 'test_*.py'
ROS_DOMAIN_ID=179 ROS_LOCALHOST_ONLY=1 python3 -s tools/ir_proposal_eval/verify_ros_ir_preview.py \
  /tmp/ir-roi-parent-build-0911/ros_ir_preview analysis_outputs
```

The build cache retains the explicit teammate/perception/production tracker include paths documented in README.md and PREVIEW_TRACKER_FINDINGS.md. For a new build, supply them as before. The runtime binary is a diagnostic executable in this standalone build, not an installed flight launch package.

## Remaining connection work

The image producer is implemented. A live preview tracker consumer still needs the controller's source-time transform, source queue generation, current gate center/heading and effective camera offset. Candidate/confirmation transitions and request/seam/worker completion/activation timestamps must then be recorded at the controller before analyzing a live missed-seam branch. This change records image ingress and processing times only; it does not claim that controller seam instrumentation or activation changes are complete.

NUC teammate HEAD advanced from 9fa3535 to d54bb4e. A separate snapshot of all 14 changed tracked files was saved under `/home/lenovo/uav/reference_repos/nuc-latest-d54bb4e-20260912`. The new changes include promotion of fresh lookahead after a crossing, pre-takeoff coordinate guards, shape-specific confirmation and ring/square alias handling. They were not silently substituted into this verified build. The adapter still uses the pinned 9fa3535 IR proposal source; the latest IR changes inspected so far affect the direct nominal fusion path, which our adapter deliberately does not call.
