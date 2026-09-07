# Historical depth coverage for recovery viewpoints

`tools/recovery_space_witness.py` under `racing_planning_ros` audits a finite set
of world points against exact-image historical depth events. It has no ROS node,
publisher, trajectory interface or clearance authority. A supported ray is not
a continuous free-volume certificate; a rejected ray means this conservative
test has not established support, not that an obstacle exists at the point.

## Input and causality

Each event carries source-instance/world/calibration scope, camera intrinsics,
uint16 millimetre depth, world-from-camera pose, identical image/pose source
timestamps and the time when both image and required odometry were available.
Only matching-scope events with source time in the retrospective query window
and availability no later than the decision are considered. Future or unrelated
payloads are excluded before validation. Duplicate eligible sources, invalid
rotations, missing positive errors and malformed depth are rejected. Queries
are bounded to 512 history events, 4096 points and a maximum 10-second window.
The caller must establish truthful scope, availability and uncertainty bounds;
this utility cannot detect an unreported VIO reset or scene motion.

The optional exact-pose export of `offline_frame_recovery_preview` uses the
existing sealed OpenVINS event parser. Its history counter is independent of
the diagnostic image counter and of the original fixture identifiers. Image
and required odometry receipt times determine conservative availability.

```bash
offline_frame_recovery_preview AUDIT_ROOT rc_latest DIAGNOSTICS_TXT \
  POSES_CSV HISTORY_FRAMES_TXT HISTORY_ODOMETRY_TXT > candidates.csv
```

The last three arguments are optional in that order. Frame rows are
`fixture_index source_ns received_ns epoch scope_boundary_ns camera_frame`;
odometry rows retain the earlier replay format. History must be chronological.
Pose CSV records the original fixture identifier, exact source/pose times,
availability and world-from-camera translation/quaternion. Images without a
diagnostic are exported without inventing a diagnostic or projection advice.

## Geometry

The point is transformed into each historical camera. A positive relative
position error radius is enclosed in a coordinate box. All projected box-corner
extrema must lie inside the image and configured valid depth range; no image
clamping, invalid-depth filling or stale-pose substitution is performed. Every
pixel in the floor/ceil footprint must contain an in-range depth return farther
than the maximum witness depth plus the depth error.

Separately, a normalized image-frustum half-space test can establish that an
entire error ball is outside at least one camera plane, independent of sensor
range or depth values. Passing all individual plane tests is only a necessary
condition for overlap, not evidence of free space.

The recorded-data driver places 27 body-box points at the start, midpoint and
end of a hypothetical 0.20 m fixed-attitude backward translation (81 witnesses).
The experimental 400x400x200 mm box is IMU-centred, with 20 mm tracking and 50 mm
additional half-extent margins. Camera-to-IMU conversion is independently
cross-checked against timestamp-interpolated raw IMU positions. Newly entered
space is reported only for points more than the 50 mm error radius outside the
initial inflated box, avoiding conclusions based solely on the camera not
seeing its current aircraft body.

The additional 50 mm relative-position error and 20 mm depth error are explicit
offline sensitivity assumptions, not calibrated operating bounds. In particular,
historical pose drift, rotation errors, dynamic scenes and actual attitude
changes require their own validated bounds before any execution use. Even all
81 rays passing would not establish the volume between them.

## Recorded result, 2026-09-07

The frozen projection comparison selected 27 backward viewpoints from 283
diagnostic images. The original export had 313 PNGs. Read-only extraction from
NUC `nuc-13` added 186 earlier PNGs from the same bag, giving 499 exact-pose
images and a complete 10-second retrospective window for every candidate.
Additional camera intrinsics and frame names were constant; 29 recorded VIO
sanity samples were true and the prefix reset-counter vector was unchanged.
This supports the scoped offline comparison, not an online world-validity claim.

| History window | Causal images per candidate | Candidates with a newly entered frustum-blind witness | Candidates failing the ray-support test |
| --- | ---: | ---: | ---: |
| 0.5 s | 15 | 27/27 | 27/27 |
| 2 s | 60 | 27/27 | 27/27 |
| 10 s | 299 | 0/27 | 27/27 |

The earliest eligible 10-second images are about 9.9723 s old. Expanding the
history **removed** the earlier geometric-blindness finding. Do not preserve
the 313-image conclusion as if it covered the full recording.

All 81 witnesses per candidate lack conservative footprint support. An
independent implementation using SciPy rotations, normalized planes, explicit
box-corner projection and original PNGs reproduced all 81 candidate/window
results. In the 10-second comparisons, all 218110 geometrically eligible depth
footprints contained an out-of-range or missing pixel: 212950 included zero and
215614 included depth above 3 m (categories overlap). A nominal single-pixel
check would support 35–44 of 81 points, illustrating why the footprint test
cannot be replaced by a centre pixel. These counts include the full witness
set, not just newly entered points, and repeated observations are not independent.

Seventeen new unit tests pass through CTest. The expanded pose-export run
produces a byte-identical projection-candidate CSV to the frozen prior run.
No `VerifiedCorridorEvidence`, motion command, launch change or deployment is
created by this work.

## Reproduce the recorded audit

```bash
python3 ros2_ws/src/racing_planning_ros/tools/audit_recovery_space.py AUDIT_ROOT \
  --poses AUDIT_ROOT/recovery_space_full_event_poses.csv \
  --prefix AUDIT_ROOT/recovery_space_prefix \
  --output AUDIT_ROOT/recovery_space_full_audit
```

The prefix contains `metadata.json` and independently numbered PNGs; existing
fixtures are preserved. Without `--prefix` and `--poses`, the driver audits the
original local export. Full data, extraction script, independent verification
and the Chinese report live in the main workspace under
`analysis_outputs/version_audit_20260907/`. NUC access in this audit only read
the original SQLite bag; artifact extraction and code changes were local.
