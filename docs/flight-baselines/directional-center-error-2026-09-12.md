# Directional center-error audit, 2026-09-12

Decision: retain this as an offline diagnostic. Replacing only the transform
rotation's isotropic center bound with its exact directional support does not
recover any additional position-feasible recorded rectangle publication in the
checked scenarios. Do not expand the live message contract for this term alone.
This does not undo the separately implemented 3D body-envelope correction.

## Evidence and method

The 19:55 flight contains 35 complete, unmerged rectangle publications with an
exactly matched raw detection, image-time VIO transform and body projection.
These are repeated publications, not 35 independent flights. Match by exact
source stamp, transformed center (1e-7 m), gate axes, and reproduced error ledger.
Reject duplicate stamps, mismatched profiles, and body-audit input fingerprints.

The configured transform rotation radius remains 0.035 rad. For source center p,
unit axis a, radius r=|p| and gamma=acos(a.p/r), the displacement interval is:

```
[r*cos(min(pi, gamma+theta))-a.p,
 r*cos(max(0, gamma-theta))-a.p]
```

Use the greater absolute endpoint as the symmetric directional reserve. Retain
the detector base, plane RMS, translation bound, numeric residual, safety, and
max(embedded tracking, required tracking). This is an ordinary float64 offline
comparison of the same assumed rotation ball, not calibrated sensor accuracy or
an outward-rounded online certificate. Gate angle erosion is not recomputed.

| Direction | Median saved per side | Maximum saved per side |
| --- | ---: | ---: |
| Gate width | 0.00580 mm | 0.21060 mm |
| Gate height | 0.03092 mm | 4.31012 mm |
| Gate normal / depth | 33.63356 mm | 59.17843 mm |

A gate ahead of the camera is mainly displaced sideways by rotation error;
its range changes much less. This explains why the largest gain is in depth,
which does not enlarge the limiting vertical opening in this comparison.

With the assumed 1.20 x 0.70 m opening and confirmed 0.40 x 0.40 x 0.20 m body
at source attitude, the 0.02 m tracking diagnostic remains 22/35 position-positive;
with an additional 5 degree body attitude ball it remains 6/35. At 0.08 m and
0.16 m tracking both remain 0/35. All four body variants and all three tracking
scenarios preserve their previous counts. The 0.02 m case is not a proposal to
reduce the execution allowance. Positive position regions are not path admission:
all these rectangles still lack a quantified in-plane angular bound.

## Why plane RMS cannot be reassigned to depth alone

`racing_perception_cpp/include/racing_perception_cpp/square_frame_geometry.hpp`
computes plane RMS from the smallest point-cloud covariance eigenvalue
(lines 104-125), but computes aperture center from percentile extrema or recovered
bar locations (lines 202-206, 306-325, 395-403). Translating every input point
within the plane changes the estimated center without changing covariance or
plane RMS. Rotating a planar frame within its plane also leaves plane RMS
unchanged. Thus a small RMS neither bounds in-plane center bias nor certifies
rectangle roll accuracy. This is a structural observability limitation, not a
measurement of drift in this flight.

The adapter deliberately adds plane RMS to an independently configured base
bound; it does not claim RMS itself is a statistical confidence interval. Removing
that inflation needs a reviewed detector error model. The angular search's
sub-degree resolution likewise does not supply a bound on the correct frame axis.

## Next work with potential practical benefit

1. Establish usable inner-opening geometry from supported bar interiors or an
   explicit course inner-size model. Measured outer dimensions alone do not give
   inner dimensions; the current 0.70 m height remains an assumption.
2. Expose fit support and perturbation diagnostics for rectangle center and
   in-plane orientation. Assess them on recorded clipped/full observations;
   repeatability can support a model but does not independently certify bias.
3. Preserve the source, dimensions and error provenance when an established
   complete opening receives partial observations. Unknown quantities must remain
   explicit; partial data should update only the constraints it observes.

No flight-control code, live parameters, launch configuration, NUC deployment or
arming state changed for this audit.

## Reproduction and validation

From `ros2_ws/src/racing_planning_ros/tools`, run:

```
python3 -s -m unittest test_directional_center_error test_aperture_conservatism test_body_envelope
python3 -s audit_directional_center_error.py TELEMETRY_JSON SHADOWS_JSON SNAPSHOTS_JSON BODY_AUDIT_JSON PROFILE_YAML --output RESULT_JSON
```

Use the full body-audit artifact (with `rows`), not its checked-in summary. The
companion JSON records exact input paths and SHA256 fingerprints. Ten new tests
cover analytical extrema, 80,000 deterministic sampled rotations, frame invariance,
invalid inputs, exact-source joining and profile/provenance rejection. Ten existing
body/projection tests are also run. Sampled checks support the analytical derivation;
they are not exhaustive trajectory or flight verification.
