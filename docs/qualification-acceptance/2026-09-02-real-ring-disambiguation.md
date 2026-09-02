# Real near-field ring regression, 2026-09-02

The course-prior veto in `7f83aa7` rejected a real third ring at bag offset
141.885239346 s. Synchronized infrared/depth/guidance header:
1788346868209474121 ns. The 2064 original cluster samples are retained in
`racing_perception_cpp/test/fixtures/actual_ring_t141_885.txt`.

The cropped ring also supports three sides of a minimum bounding rectangle.
Three-side support plus rectangular dimensions therefore does not by itself
justify discarding the existing ring fit. The bounded exception now requires
strict-majority annular support, no weaker than rectangular support, using the
rectangle's metric band and the same finite-point denominator. It preserves
the original ring pose, normal and quality; it does not infer a new aperture.

In this actual ambiguous frame, annular support is 1490/2064 (72.19%), versus
35.998% rectangular support. At the actual first-square offsets 3.8/18.3 s,
the respective supports are 49.32%/63.11% and 50.69%/55.44%; both retain the
structural veto. These two recorded square clusters are also test fixtures.
Same band does not make the models universally equivalent: the rectangle
describes an outer envelope and the annulus a fitted centerline. The majority
rule is conservative evidence for this ambiguity branch, not a general shape
classification proof. Global circle thresholds and full-square checks remain
unchanged. Legacy and shadow share the candidate correction, not selectors.

Evidence: historical-header tests show `713ac4a` retains the recorded ring but
fails the recorded-square negatives; `7f83aa7` does the opposite. The fix passes
both. Local Release build and 69 gtests passed (71 including CTest wrappers).
The offline 17-frame ring sample retains all 16 baseline positive target
geometries; only the 141.885 s positive exercises the new branch. The existing
111.8 s lower-crossbar example still has no usable aperture center.

Full frame evidence is at
`/home/lenovo/uav/flight_data/20260902_204221/actual_ring_validation/equal_band_validation.json`.
These are offline frame checks, not successful three-gate flight or temporal
tracking validation. Per the user's scope, further work targets the actual
competition obstacles and subsequent flight bags, not open-ended synthetic
shape coverage. Deploy as an isolated perception overlay; retain `713ac4a`
for explicit rollback. Do not deploy the superseded `7f83aa7` candidate alone.
