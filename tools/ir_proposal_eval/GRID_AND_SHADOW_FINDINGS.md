# Device grid verification and replay shadow output — 2026-09-11

The earlier equal-pixel-grid assumption has now been checked against device evidence for this recorded configuration. A read-only SDK query on nuc-13 (172.28.62.126) used the already installed /opt/ros/humble/bin/rs-enumerate-devices -c --no-dds; it did not start image streaming. The tool was present outside the previously searched PATH.

The current D435 and the bag camera startup messages have the same device serial. The bag records Infra(1)/Y8 and Depth(0)/Z16 at848x480/30Hz, with RealSense ROS4.58.2 and librealsense2.58.2. Current SDK queries give identical depth/IR1 intrinsics: fx=fy425.877624511719, cx424.743011474609, cy248.156280517578. Both use zero Brown-Conrady coefficients. Depth-to-IR1 rotation is identity and translation is zero. Recorded depth CameraInfo agrees within1e-6 pixels, with zero plumb-bob coefficients, identity rectification, and a rectified projection consistent with K.

This reconstructs the missing grid evidence using the same device and its recorded configuration; it does not claim the bag contains IR CameraInfo. No VIO camera calibration file was substituted for the factory image projection. Calibration evidence is specific to this device/profile; it must be refreshed and checked for changed cameras, profiles or rectification.

## Implementation and verification

DSH implemented a bounded grid-bundle contract validator and13 tests. Codex independently ran them, added rectified-projection checks and oversized-number rejection, and verifies the bundle by reconstructing it from raw SDK/ROS files, including their hashes. Additional tests check modified bundles and hashes. In total the offline Python suite now has43 passing tests; the23 previously verified C++ cases are unchanged.

replay.py now accepts --grid-evidence and validates the raw-backed bundle before enabling paired ROI processing. It rejects simultaneous --grid-evidence and --assume-equal-pixel-grid. The output records its evidence and source-pair manifest hashes. CLI negative checks confirmed that a changed source-pair manifest and conflicting calibration modes are rejected before a shadow output is written. Old conditional replay files remain historical results.

shadow_preview.py exports one JSONL row per exposure, preserving every full-frame baseline geometry verbatim. Supplemental fits must be independently circular, nonpartial, have finite geometry/normal and quality>=0.6, and remain novel across the three diagnostic association radii. Nearby supplemental circle fits are deduplicated; distinct candidates remain explicit ambiguity. The export preserves source camera/depth nanoseconds and camera_depth_optical_frame. It has no target epoch or target identity assigned, and explicitly has control_authority=none. These are preview candidates, not crossing permission.

Verified replay produced300 shadow rows, preserving all300 baseline lists exactly. The same8 exposures supplied supplemental candidates:227,239,242,245,258,259,260,261. This does not change the earlier distinction between1.17s earlier first evidence and0.13s earlier continuous evidence.

## Reproduction

Raw files are in the untracked analysis_outputs directory:
- current_realsense_calibration.txt
- recorded_realsense_rosout.json
- recorded_camera_metadata.json
- source_paired_frames_300/pairs.json and images

```sh
python3 -s tools/ir_proposal_eval/build_grid_evidence.py \
  analysis_outputs/current_realsense_calibration.txt \
  analysis_outputs/recorded_realsense_rosout.json \
  analysis_outputs/recorded_camera_metadata.json analysis_outputs/grid_evidence.json
python3 -s tools/ir_proposal_eval/replay.py /tmp/ir-roi-parent-build-0911/replay \
  analysis_outputs/source_paired_frames_300 analysis_outputs/replay_device_verified_300.json \
  --grid-evidence analysis_outputs/grid_evidence.json --arbitrate-shapes
python3 -s tools/ir_proposal_eval/shadow_preview.py \
  analysis_outputs/replay_device_verified_300.json analysis_outputs/source_paired_frames_300/pairs.json \
  analysis_outputs/grid_evidence.json analysis_outputs/shadow_preview_300.jsonl
python3 -s -m unittest discover -s tools/ir_proposal_eval -p 'test_*.py' -v
```

## Runtime boundary

This deliverable is a replay shadow exporter, not a running ROS shadow node. It does not publish onto /perception/gates/detections or alter controller subscriptions. The NUC flight deployment remains4f708fa; no flight process was started.

Before a live preview connection, the candidates need the existing source-time PlannerFrameAdapter transform, target epoch, expected-shape/corridor selection, and ForwardGatePreviewTracker confirmation. The recording's PX4 local-position samples and mission-state telemetry were retrieved into preview_telemetry.json for that next test, but the actual active gate reference and effective camera-to-IMU offset are not fully recovered yet. The bag parameter-event search did not contain planner_camera_to_imu_offset_s; its source default must not be silently substituted as a measured effective value. Therefore this stage does not claim those8 candidates were accepted by the actual preview tracker, or that any planning/execution delay improved.
