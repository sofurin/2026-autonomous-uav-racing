# Supplementary full rectangles from depth contours

The rectangular detector can miss a distant gate whose posts and crossbars
are visible but split into separate 3-D clusters. Increasing global sampling
density alone did not recover the second rectangle in the reviewed recordings.

`depth_frame_proposals_enabled` adds same-image rectangle observations to the
full scene batch. It defaults to **false** and requires
`full_frame_batch_every_frame: true` (which also requires circle detection).
No launch configuration enables the option automatically.

## Measurement path

1. Propose image-space holes in overlapping depth layers, using the configured
   camera and nominal rectangle opening. A 7-pixel morphological closing affects
   proposal masks only; it never supplies depth values or fitted geometry.
2. Collect original measured depth samples inside each proposed region at stride
   3, preserving the full-image camera calibration and pixel coordinates.
3. Separate a plane using deterministic bounded RANSAC, requiring at least half
   of the region's original sampled points to support it.
4. Run the existing full rectangle checks, including four-side support, hollow
   structure, course priors and circularity arbitration. Structural partials
   cannot be promoted through this path.
5. Reject conflicting same-image layer poses before deduplication. Their normals
   and unsigned width axes must agree within 0.2 rad for centers within 0.3 m.
   Existing full observations take precedence; a same-location structural partial
   can be replaced by the new complete observation in the scene batch.

At most 128 regions and 32 pre-deduplication accepted candidates are considered.
Overflow discards the entire supplement and preserves the original batch rather
than silently publishing a selected subset. Inputs and the image/depth search
range are bounded. The legacy detector's tracking and guidance inputs are not
modified, although enabling additional processing can change frame scheduling.

## Source and authority

The supplement shares the current depth image's header, source index and full
scan metadata. It is computed before the one scene batch is published, so a
second depth-layer proposal is never a second temporal confirmation. It consumes
no future images, gate sequence, VIO history or manually selected image region.

This is a full-observation recovery path. It does not replace historical full
aperture plus current partial-update logic, infer unknown occluded bars, measure
actual net opening dimensions, or establish calibrated pose-error bounds.
All existing planner association, freshness, aperture-budget and executor checks
remain in force. An emitted shadow MINCO candidate is not crossing authorization.

## Verification

`test_depth_frame_proposals` includes an original recorded depth frame, preservation
of the front observation, negative panels/discs/rings/missing beams, conflicting
layer poses, overflow and invalid input. Fixture provenance is alongside the data.

The NUC offline integration uses the original camera/VIO/mission-message order
on localhost domain 183 and the current unified shadow planner. Production flight
launchers are not switched by the replay. Analysis artifacts are kept outside the
repository under `analysis/second-rectangle-integration-20260913`.

Final three-bag replay (2026-09-14), using the same course profiles:

| Recorded bag | Before: two-gate candidates | Supplement enabled |
|---|---:|---:|
| 20260904_011902 | 2 circle–circle | 2 circle–circle |
| 20260908_231334 | 0 | 36 rectangle–rectangle |
| 20260910_203046 | 0 | 0 |

The 09-08 two-gate candidates occur from 10.075 to 12.910 seconds after takeoff,
before the recorded first crossing state begins at about 13.216 seconds. Their
rear gate retains one identity and 18 distinct complete source observations;
maximum pairwise center difference is 0.060 m in the recorded VIO world frame.
This is repeatability within that selected window, not absolute pose accuracy.
The five native perception test executables pass all 255 cases, including six
new cases. Source timestamps, course prefixes and historical full references
pass the offline audit. No candidate gains crossing authorization; the existing
error-budget aperture checks still report no verified region in this window.
