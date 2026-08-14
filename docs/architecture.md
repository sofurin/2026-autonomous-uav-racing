# System Architecture

## Source-of-truth boundary

As of 2026-08-14, the project has one target architecture but two runtime
generations. They must not be described as one interchangeable workspace.

| Layer | Location | Role | Status |
| --- | --- | --- | --- |
| Canonical project repository | this Git repository | Team-owned `racing_*` packages, reproducible container, tests and documentation | Migration target; clean candidate built and tested on the NUC |
| Current NUC flight runtime | `/home/zjutdeus/docker_ws/uav` | Legacy `uav_*`, modified OpenVINS and PX4 ROS 2 interface underlay | Current hardware truth; frozen during migration |
| Old NUC competition checkout | `/home/zjutdeus/docker_ws/2026-autonomous-uav-racing` | Historical dirty checkout | Not a deployment or migration source |
| Stage-0 evidence | `/home/zjutdeus/docker_ws/stage0_*` and local `.codex_tmp/` | Snapshots, bundles, logs, probes and isolated builds | Audit-only; never sourced by flight launch |

The canonical repository now owns both former `uav_controller` bridge
responsibilities: `racing_camera` owns PX4-to-ROS IMU adaptation and
`racing_localization` owns guarded OpenVINS-to-PX4 visual odometry. The exact
PX4 ROS 2 interface revision is pinned, but the reviewed OpenVINS modifications
are not yet imported by `dependencies.repos`. Until OpenVINS is available at a
controlled revision and the isolated stack passes the remaining acceptance
gates, the legacy NUC runtime remains the hardware baseline.

See
[`ADR-003`](decisions/ADR-003-canonical-source-and-legacy-runtime.md) for the
decision and migration rule.

## Target package architecture

```text
racing_bringup                 launch ownership and runtime composition
├── racing_description         vehicle model, sensor extrinsics and TF
├── racing_camera              D435, PX4 IMU adaptation and VIO entry point
├── racing_localization        VIO validation and PX4 estimator input
├── racing_perception          gate geometry, tracking and guidance
├── racing_px4_control         mission state and PX4 Offboard interface
└── racing_simulation          PX4 SITL, Gazebo worlds and sensor adapters
```

The package names describe responsibility, not process order. Runtime data
flows through the following boundaries:

```text
D435 infrared/depth ──> racing_camera ──> OpenVINS ──> racing_localization
          │                                      │             │
          └────────> racing_perception           │             │
                         │ gate guidance          │             │
                         v                        │             v
                  racing_px4_control ── /fmu/in/* ──> PX4
                                              /fmu/out/* ──┘

racing_bringup owns which processes start; racing_description owns TF;
racing_simulation substitutes hardware adapters without changing downstream
topic contracts.
```

There is intentionally no empty `racing_planning` or custom-message package
yet. Those packages should be created only when their first owned interface
and executable are implemented.

## Responsibility boundaries

- The workstation is for development and monitoring; it is not in the flight
  control loop.
- The NUC owns camera/VIO processing, perception, mission decisions and
  high-level trajectories.
- PX4 owns state estimation used by its controllers, stabilization, failsafe,
  arming authority, actuator mixing and motor output.
- Team ROS 2 nodes communicate with PX4 through version-matched `px4_msgs` and
  Micro XRCE-DDS topics. Commands enter on `/fmu/in/*`; telemetry leaves on
  `/fmu/out/*`.
- Hardware launches start idle. Automatic arming is forbidden outside the
  dedicated SITL demonstration entry point.

## Current verified state

The evidence levels below are deliberately separate.

| Capability | Evidence on 2026-08-13 | Boundary |
| --- | --- | --- |
| Legacy NUC source recovery | Runtime, OpenVINS and competition working trees archived and imported as immutable Git snapshots | Snapshots are local evidence, not yet controlled dependencies |
| Legacy clean build | Eight packages built twice from isolated prefixes; project tests passed | Proves software build/test only |
| Canonical candidate on NUC | Six pre-localization `racing_*` packages built; VIO contract and workspace tests passed | Candidate used the frozen legacy underlay; the seventh package is only locally build-verified |
| Disarmed PX4 input | PX4 reported disarmed; no `/fmu/in` publishers or control nodes were present | No command, arming or motor verification |
| Live D435/VIO input | Camera, IMU and VIO rates and a 45-second static quality sample were observed | Read-only sensor/VIO validation, not flight validation |
| Square-gate flight | Historical Python square-gate chain has flight evidence | Current C++/canonical chain still needs the five-flight gate |
| Raw stereo rosbag retention | Camera publishes near 30 Hz, but raw stereo recording did not retain the full rate in the tested configuration | Recording throughput remains an open stage-0 risk |

Detailed evidence and acceptance thresholds live in
[`stage-0-acceptance.md`](stage-0-acceptance.md) and
[`stage-0-runs/2026-08-13-nuc-baseline.md`](stage-0-runs/2026-08-13-nuc-baseline.md).

## Migration gates

The canonical repository becomes the NUC flight source only after all of these
are true:

1. The required OpenVINS and bridge/controller revisions are available from a
   controlled source and locked by the repository, or their required code is
   migrated into an owned package.
2. A clean NUC image builds the complete underlay and the six `racing_*`
   packages without sourcing `/home/zjutdeus/docker_ws/uav/install`.
3. The isolated install passes disarmed D435, IMU, VIO and PX4 DDS checks.
4. Rosbag settings retain the acceptance topics at their required rates.
5. The designated operator completes the stage-0 flight gate with retained
   bags and no safety violation.

Until then, do not copy individual files between `uav_*` and `racing_*` during
flight preparation. Changes move through reviewed Git commits and are tested in
an isolated candidate checkout.
