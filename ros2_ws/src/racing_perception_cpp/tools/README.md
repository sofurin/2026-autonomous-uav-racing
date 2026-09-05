# Partial-passage geometry probe

`probe_partial_passage.cpp` is an offline sensitivity experiment. It reads the
2026-09-05 exported depth format (little-endian `int32 height, width`, followed
by row-major `uint16` millimetres), reconstructs the largest depth cluster, and
tests the intersection of three conditional partial-frame models. It does not
start ROS or issue vehicle commands.

This first sensitivity probe intentionally retains the original requirement
that each size independently proves clipping. For the current joint-model
transition behavior, use `assess_partial_cluster` and the ROS assessment below.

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

## Isolated ROS assessment and regression

The `partial_passage_assessment` executable is a separate producer, disabled by
default and absent from flight launch files. Its only application output is
`perception/gates/partial_passage_assessment` (`PartialPassageAssessment`). It
does not publish legacy guidance, gate poses or PX4 commands. Enabling it requires
an explicit model name, outer width and 1–8 increasing outer heights, opening
width/height, conservative plane-projected body width/height, pose and tracking
error half-widths, and positive safety margin. See the verification script's
`profile` for the exact parameter names and **offline assumptions**, not flight
defaults. Parameters are startup configuration; restart to change a profile.

Every configured height must contribute a geometrically supported conditional
location to the intersection. At least one height must independently establish
sensor clipping of the same current cluster. A different height whose inferred
beam has entered the image may remain unresolved and keep constraining the
region, provided the same two posts reach the image boundary and its interior
occupancy test still passes. No height is discarded or declared physically
refuted from missing beam pixels. Invalid projections, inadequate boundary
support, incompatible geometry/directions and an empty common region reject
the cluster. The strict single-model detector API is unchanged.

All depth clusters are
examined; multiple region-bearing clusters produce `STATUS_AMBIGUOUS` and empty
geometry. The reference model's conditional aperture centre remains in
`plane_pose`; `target_point` is separately selected from the common polygon.
Every message has `assessment_only=true`, including conditional results.

The node requires a target epoch and accepts only strictly increasing source
image timestamps no older than `validity_timeout_s` (default 0.5 s). It also
expires results using steady receive time, even if ROS time stops. Epoch/shape
changes and entry into `takeoff` clear geometry and establish a source-time
boundary. Invalid inputs and empty/ambiguous observations clear it immediately.
The transient-local publisher retains the cleared result for late subscribers.
A consumer must still check source age itself if this process stops. A ROS
clock reset backwards requires restarting this assessment session; old source
ordering is deliberately not relaxed. This node has no persistent target
association or swept-trajectory clearance check.

Camera subscriptions match the existing RealSense node: reliable, keep-last 1.
The source stamp is rechecked after processing, so reliable delivery cannot make
an old image valid. Input topic names, output topic, sampling stride, cluster
tolerance/count and depth range are startup parameters.

To run the self-contained transport/lifecycle check after building and sourcing
the two packages in an isolated install (requires the exported 195-frame
directory including `frames.json` and `context.json`):

```sh
source /tmp/passage-runtime-install/setup.bash
ROS_DOMAIN_ID=181 ROS_LOCALHOST_ONLY=1 /usr/bin/python3 -s tools/verify_partial_passage_runtime.py \
  /tmp/passage-runtime-install/racing_perception_cpp/lib/racing_perception_cpp/partial_passage_assessment \
  /tmp/first_frames_full_20260905 /tmp/passage-runtime-evidence
```

The script owns and closes its assessment processes. Recorded images retain
their source stamps and original target epochs under a controlled ROS clock.
Lifecycle probes then reuse one recorded positive image with synthetic stamps;
the two simultaneous frames are a synthetic ambiguity fixture. These checks
are ROS transport/contract tests, not flight timing or clearance measurements.
