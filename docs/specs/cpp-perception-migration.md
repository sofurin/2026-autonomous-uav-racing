# Spec: C++ Multi-Shape Perception Migration

## Objective

Replace the Python depth-processing hot path with an independently owned C++
ROS 2 node while preserving the existing qualification mission contract. The
migration addresses the measured 150--204 ms Python frame latency and the
circle-lock failure in which a confirmed shape disabled the other detector or
cropped an expanding ring.

## Assumptions

1. `racing_px4_control` and `racing_bringup` remain consumers of the existing
   `/perception/square_gate/*` topics; they are not rewritten for this migration.
2. The teammate repository is read-only reference material. The replacement is
   built, tested, committed, and launched entirely from this repository.
3. Shape is an observation attribute, not target identity. Rectangle and circle
   channels remain concurrently available and the spatial target lock arbitrates
   between them.
4. The Python node remains an explicit rollback backend until C++ bag replay and
   staged hardware regression pass. It is not deleted in the first migration.
5. This work does not authorize an armed flight; flight remains a separate user
   command after software and replay acceptance.

## Interface Contract

The C++ backend must accept the existing depth, camera-info, expected-shape, and
target-epoch inputs and publish the existing pose, normal, measured size, nominal
opening size, confidence, shape, valid, guidance error, safe clearance,
passability, centered, and guidance-valid outputs with the same message types.

The launch interface adds one backend selector:

```text
perception_backend:=python|cpp
```

Both backends use `config/square_gate.yaml`. Only one backend may publish the
contract topics in a launch. The selector defaults to `python` until the replay
acceptance below passes, then changes to `cpp`; `python` remains available for
rollback during staged flight validation.

## Project Structure

- `ros2_ws/src/racing_perception_cpp/`: C++ geometry, clustering, tracking,
  selector, ROS node, and CMake package.
- `ros2_ws/src/racing_perception_cpp/test/`: deterministic geometry, target-lock,
  and interface tests.
- `ros2_ws/src/racing_bringup/`: mutually exclusive backend launch selection.
- `ros2_ws/src/racing_perception/`: existing Python rollback backend and shared
  YAML calibration during the migration window.

## Commands

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_ws/src --packages-select \
  racing_perception racing_perception_cpp racing_bringup --symlink-install
colcon test --base-paths ros2_ws/src --packages-select \
  racing_perception_cpp racing_bringup --event-handlers console_direct+
colcon test-result --verbose
```

Recorded D435 depth bags are replayed once against each backend with identical
parameters. Reports include processed frames, valid detections, mean/P95 latency,
output rate, selected shape transitions, and target-loss gaps.

## Testing Strategy

1. Contract tests assert exact topic names/types and target-epoch reset behavior.
2. Geometry tests cover square rejection of rings, ring rejection of rectangles,
   clearance, nearest-first selection, and cross-shape spatial continuity.
3. The historical D435 ring bag verifies full-frame ring detection while a
   rectangle target is locked.
4. Existing Python, mission-controller, and bringup suites remain green.
5. Only after replay acceptance: unarmed live-camera soak, then separately
   authorized single-obstacle and mixed-obstacle staged flights.

## Boundaries

- Always: preserve topic types, target-release semantics, calibration values,
  failsafe inputs, and a one-command rollback backend.
- Ask first: armed flight, PX4/QGC parameter changes, camera extrinsic changes,
  or deletion of the Python backend.
- Never: modify the teammate repository, run both publishers simultaneously,
  relax geometry merely to improve detection counts, or claim hardware success
  from build/bag results.

## Success Criteria

1. C++ publishes the complete existing perception contract without mission-layer
   changes and responds to `target_epoch` within one processed frame.
2. Rectangle and circle candidates remain available after target confirmation;
   circular detection uses the full depth frame.
3. On the retained raw D435 bag, accepted detections and maximum target-loss gap
   are no worse than the Python baseline on the same interval.
4. Mean processing latency is at most 120 ms and sustained output is at least
   8 Hz on the NUC; no stale-frame queue is introduced.
5. All selected-package builds/tests and the existing repository regression pass.
6. The backend defaults to C++ only after criteria 1--5 pass; Python remains an
   explicit rollback until staged real-flight evidence is collected.

## Open Question

After successful C++ replay and staged regression, removal of the Python detector
will be a separate reviewed cleanup rather than part of this migration.
