# ADR-014: Event-time camera-to-world gate observation boundary

- Status: Accepted; partially superseded by ADR-015
- Date: 2026-09-01

## Context

`GateDetectionArray` expresses every candidate in its image/depth frame, while
`GateTrackManager` accepts only observations expressed in one fixed world frame
with conservative geometry uncertainty and sealed provenance. Relabeling a
camera-frame center as world geometry, using the latest vehicle pose, or using
the legacy controller's planar position-and-heading approximation would ignore
the detection event time, roll/pitch, camera extrinsics, and height.

The current repository also cannot prove that the deployed TF graph closes from
the OpenVINS world/IMU frames to `camera_depth_optical_frame`. Detector
`plane_rms_m` and quality scores are not conservative center or normal error
bounds. A full-frame detector pass proves only that the algorithm processed the
image; it does not prove that the camera view covered every possible gate in the
course corridor or behind an occlusion.

## Decision

- Keep `racing_planning` independent of ROS. Put the ROS-message conversion
  seam in a separate `racing_planning_ros` package with no PX4 or controller
  dependency.
- The pure adapter accepts one `GateDetectionArray`, one externally obtained
  rigid transform for exactly the same source frame, source-frame index, and
  nonzero event timestamp, explicit nonzero tracker/world/clock provenance, and
  an audited uncertainty profile. It performs no TF lookup, subscription,
  publication, or vehicle command itself.
- Transform centers with the full three-dimensional rigid transform and normals
  with rotation only. Derive a gate normal by rotating the gate pose's local
  `+Z` axis and preserve the detector contract that it points toward the
  observing camera.
- Reject rather than partially consume a batch when its frame or timestamp does
  not match the transform; provenance is zero; the frame is cropped, truncated,
  depth-insufficient, contains rejected candidates or unknown flags; required
  supported shape detectors did not run; resource bounds are exceeded; or any
  pose, quaternion, dimension, quality, shape, or metadata invariant fails.
- Require an audited strictly positive minimum `valid_depth_fraction`. A
  completed but lower-coverage pass, including a zero-depth empty batch, is not
  negative gate evidence and must not advance track aging or deletion.
- Reject unknown shapes for this schema version. Silently dropping one could
  remove a spatial conflict and make course order appear unique.
- Require strictly positive, shape-specific detector center/normal bounds and
  strictly positive transform translation/rotation bounds. Combine them with
  outward-rounded arithmetic; never use zero defaults or treat fit RMS/quality
  as a probability or standalone safety bound.
- Admit conversion only under the supported strict floating-point environment:
  round-to-nearest, gradual underflow, masked exceptions, default x87 extended
  precision, and the configured non-fast-math build. Binary64 operations plus
  one successor step form each arithmetic upper bound; an incompatible thread
  environment is rejected before geometry arithmetic begins.
- Catch allocation and other internal exceptions at this ROS/core boundary and
  return an explicit rejection reason without a batch.

## Consequences

The adapter can now be tested without a running ROS graph, NUC, or flight
controller, and a valid output can be passed to the sealed tracker without
mixing camera and world coordinates. A future shadow node must still obtain the
exact event-time transform, lock publisher identity, detect clock/world resets,
and fail closed instead of querying the latest transform.

This decision does not prove the deployed TF chain, calibration bounds, camera
coverage, gate-order completeness, a crossing, a safe passage, a trajectory, or
vehicle-motion authority. Until new ground/bag evidence establishes those
facts, even a later selector `TargetReady` result remains diagnostic-only.
