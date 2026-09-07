# Current-frame boundary observations

`observe_frame_boundaries(points, camera, width, height)` describes an upright,
approximately front-facing structure from one current depth cluster. The result
is shared geometry code, currently exercised offline. It is not wired into a ROS
publisher, controller, or shadow planner.

The optional result contains:

- `plane_origin`: measured point-cloud mean in the camera optical frame, in metres;
  this is **not** a gate or aperture centre.
- `plane_normal`: unit normal facing the camera.
- `plane_rms_m`: RMS distance to the fitted plane.
- `supported_side_mask`: measured, extended, approximately straight side bands;
  left/right/top/bottom bits are 1/2/4/8. Axes follow optical right/down projected
  onto the plane. Missing bits mean **unknown**, not confirmed absent.
- `image_contact_mask`: at least three measured points within eight pixels of a
  physical image edge, using the same bit order. This margin accommodates stride-6
  sampling. Contact is independent of side support and does not prove which
  unobserved side was clipped.

The implementation requires at least 120 points, a plane RMS at most 3 cm, facing
normal magnitude at least 0.7, and visible spans at least 0.4 m on both axes.
It uses metric boundary bands and longitudinal bin fits, requires both horizontal
and vertical support, and rejects dense interiors and circular structure. These
are conservative observation limits, not certified perception accuracy bounds.
Sparse, rolled, distorted, occluded or distant frames can return no observation.

No nominal gate size is used. No hidden side is reconstructed. The result carries
no gate identity, historical persistence, free-space polygon, recovery velocity,
or passage permission. A downstream consumer will need source time, frame and
target-epoch association, freshness handling, ambiguity checks, and separate
clearance evidence. Do not use the point-cloud mean as a steering target.

## Recorded fixtures

`test/fixtures/second_gate_l_20260907.txt` and
`test/fixtures/second_gate_u_20260907.txt` were extracted from the latest remote-
control-started flight's second-gate depth segment (`rc_latest`), frame indices
148 and 208, respectively. Source depth stamps are available in the original
`analysis_outputs/version_audit_20260907/second_gate_audit/rc_latest/frames.json`.
The three columns are optical X/Y/Z in metres. Extraction uses depth 0.5–3 m,
stride 6, Euclidean cluster tolerance 0.08 m, minimum 25 points, and the largest
cluster with mean depth below 1.5 m. The two fixtures contain 1065 and 1451 points.

The L fixture's minimum measured horizontal pixel is 30; the U fixture's is 90.
Therefore neither establishes left image contact. The L fixture does establish
top contact. Earlier unfinished tests incorrectly expected left contact; those
expectations were corrected using projected recorded points, not by expanding
the image-edge threshold.

## Offline evidence, 2026-09-07

The full perception geometry suite passes 203 tests, including nine boundary
tests for recorded corners, mirrored orientation, all four synthetic corners,
complete frames, invalid inputs, panels, posts, rings, partial arcs and separated
depth planes. Three recorded/mirrored positive tests failed with the original
empty implementation.

Four extracted second-gate depth sequences contain 1131 frames. Structure
observations occur in 94/159 old-success, 109/270 old-failure, 307/419 bounded-
search, and 200/283 latest frames. The latest sequence still has a 50-frame,
approximately 1.67-second missing-observation run. These counts are not gate
recognition precision, controller guidance, or crossing success. There is no
cross-frame identity association in this experiment.

The existing detector and passage assessment code paths remain unchanged.
Results, source replay code, coverage chart, and XML/log test evidence live in
`analysis_outputs/version_audit_20260907/` of the main local workspace. No NUC
deployment or flight operation was performed for this increment.
