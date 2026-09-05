# Partial-passage geometry probe

`probe_partial_passage.cpp` is an offline sensitivity experiment. It reads the
2026-09-05 exported depth format (little-endian `int32 height, width`, followed
by row-major `uint16` millimetres), reconstructs the largest depth cluster, and
tests the intersection of three conditional partial-frame models. It does not
start ROS or issue vehicle commands.

From this package directory in the existing WSL environment:

```sh
g++ -O3 -std=c++17 -I/usr/include/eigen3 -Iinclude tools/probe_partial_passage.cpp -o /tmp/probe_partial_passage
/tmp/probe_partial_passage /tmp/first_frames_full_20260905 /tmp/partial_regions.csv
```

The exported CSV is explicitly conditional on these assumptions:

- Outer width 1.6 m; outer heights 0.9, 1.0 and 1.1 m.
- Clear opening 1.2 by 0.7 m for every hypothesis.
- A conservative common-plane body envelope of 0.4 by 0.4 m and margin 0.05 m.
- Independent bounded pose and tracking errors, each swept over 0, 0.01, 0.02
  and 0.03 m on each relevant axis.

The probe does not infer or calibrate those physical sizes, error bounds or
attitude-dependent envelope from the recording. Quality scores and plane RMS
are not substituted for positional error bounds. Three sampled size models do
not certify every possible unmeasured frame shape or bar thickness.

`missing_model` means not all three assumed sizes produced a supported clipped
frame estimate. It also occurs for full views: it does not mean the original
complete-frame detector failed. No rejected model is silently omitted before
computing the intersection. `empty_intersection` means all three models were
localized but had no positive-area common body-centre region after erosion.
`conditional_region` reports the resulting region and the point closest to the
camera forward ray's plane intersection. This is geometric feasibility, not a
certificate of free space, data association or collision-free swept motion.
