# Recover complete frames with rods extending beyond the crossbars

The shared square detector could reject a fully visible gate when its mounting
rods enlarged the enclosing height. The bar-recovery stage searched only outside
the enclosing rectangle's middle half, excluding a real crossbar that was now
inside that range. The fallback returned a structural partial with zero guidance
confidence, and the legacy controller kept searching vertically.

The crossbar candidate search now uses the horizontal interior span without the
enclosing-height exclusion. Post selection is unchanged. All four measured sides,
the hollow-aperture check, ring exclusion and course-size priors remain required.
This changes neither partial-target acquisition policy nor control authority.

## Regression fixtures

`first_frame_poles_20260907_1788757211.txt` (1163 points) and
`first_frame_poles_20260907_1788757215.txt` (1087 points) contain the largest
Euclidean cluster from two depth frames in
`gate_alignment_20260907_125855_439888`. The export takes the first recorded depth
frame at or after the filename's Unix time. Intrinsics are included on line one;
remaining lines are `u v depth_mm`. Extraction uses the live full-frame settings:
0.5–3.0 m range, stride 6, 0.08 m clustering tolerance, 25–50000 points.

Synchronized infrared shows all four fabric bars and rods continuing beyond
them. Separate diagnostic crops measured approximately 1.6 × 1.02 m outer frames;
the fix and tests use the complete clusters, without those manual crops.

The recorded regression failed on the previous implementation: partial=true,
guidance ineligible, height approximately 1.39 m. It passes after the fix.
Synthetic tests vary rod extension (0.10/0.20/0.25 m), image-plane rotation and
out-of-plane tilt; removing a crossbar must not create a full frame.

## Validation

- Release build of both perception nodes succeeded.
- 184 detector tests and 11 batch-contract tests passed; both CTest targets pass.
- Independent full-frame detector comparisons on 1379 recorded depth images:

| Window | Frames | Usable full rectangles before → after | Circle frames before → after |
|---|---:|---:|---:|
| Night flight, fourth ring | 713 | 0 → 0 | 330 → 330 |
| Daytime first gate | 396 | 64 → 212 | 17 → 17 |
| Latest flight, second gate | 270 | 5 → 5 | 0 → 0 |

No formerly usable full-rectangle frame was lost; circle outputs were identical
in these comparisons. The 148 newly usable first-gate detections have depth
1.434–1.520 m and horizontal center −0.069–0.058 m, consistent with the foreground
gate rather than the rear rings.

These are recorded-image detector results, not a mission replay or measured
flight-speed improvement. The missing-crossbar, unstable partial-circle and
continuous shadow-planning problems remain separate work. Nothing was deployed
to the NUC and no flight was started for this change.

Local derived evidence is under
`analysis_outputs/version_audit_20260907/` in the main checkout, including
`detector_frame_comparison.json` and `compare_detector_frames.py`.
