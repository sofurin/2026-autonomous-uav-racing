# NUC IR preview deployment, 2026-09-12

Deployment directory: `/root/docker_ws/deployments/planner-ir-34d806d` in
`ros2_humble_main` (host `/home/zjutdeus/docker_ws/deployments/planner-ir-34d806d`).
Controller and initial IR source: `34d806d`; this follow-up fixes the observed
Humble compressed-depth format compatibility, with no planner threshold change.

The current camera emits `16UC1; compressedDepth`, with a valid PNG signature
at byte 12. The original producer required an explicit ` png` suffix and rejected
all live pairs. Accept exactly the legacy and explicit PNG formats; retain the
payload signature, decoded 16-bit type, grid, calibration, timestamp, epoch and
geometry checks. Reject RVL, float-depth and malformed suffixes. Two regression
tests fail against the previous check and pass after this change.

Pinned dependency headers are from perception `f52df6f` and teammate IR proposal
snapshot `9fa3535`. The older perception sources in the controller checkout are
not used to build the IR producer. Existing production perception/VIO installs
are reused. The previous deployment manifest verified without mismatches.

The runtime launch files copy the previous deployed launch configuration, add
preview topic forwarding, start the validated live IR wrapper and join, and
record candidates, merged detections, IR evidence and status. The diameter used
for the detector also sets the IR nominal radius (currently 1.0 m / 2).
Mission start can be disabled for ground verification. `auto_start` and
`allow_arming_command` stay false. No start service or arm command was requested.
The previous three-gate task sequence and limits stay at rectangle, rectangle,
circle, 1.0 m/s and 1.5 m/s². Square IR experiments are excluded.

NUC native Release build and tests: controller 352 tests / 11 CTest suites;
IR 38 tests / 5 CTest suites; Python 51 tests. Deployment runtime logs, manifest
and ground verification results live in `runtime/` beside the launch script.
Previous deployment remains available at
`/root/docker_ws/deployments/planner-sequence-4f708fa/runtime/launch_standby.sh`.
Stop the current stack before using either launch; do not run both at once.

Ground validation with camera, production perception, IR preview/join, controller,
OpenVINS and recording active (20 s observation): IR 29.99 Hz; IR processing
median 14.26 ms, p95 20.04 ms, max 22.97 ms; joined source age median 50.26 ms,
p95 56.94 ms, max 65.59 ms. Observed added join receipt delay median 2.66 ms,
p95 15.44 ms (subscriber scheduling is included). Within the common received
source interval all 358 baseline frames have one joined output, with zero missing
or duplicated frames. Different total stream counts include initial DDS discovery.
VIO output approximately 100 Hz, sanity true. PX4 landed and disarmed, mission
standby, mission start disabled; no vehicle commands observed during the probe.
No novel circles in this static ground view: this verifies the live data path and
load, not an actual IR-assisted crossing or a flight-speed gain.
