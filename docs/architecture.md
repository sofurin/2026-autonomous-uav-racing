# System architecture

## Source-of-truth order

As of 2026-08-14, conflicts are resolved in this order:

1. fresh read-only NUC inventory and retained flight evidence;
2. the immutable `baseline/nuc-live-20260814` source snapshot;
3. the active `uav_*`/OpenVINS/PX4 ROS 2 source imported from that snapshot;
4. archived historical NUC and local donor code in
   `archive/racing-donor-20260814`, Git history and the external recovery
   archive.

This reverses the old assumption that the local `racing_*` generation was the
future flight source. See
[`ADR-004`](decisions/ADR-004-nuc-authoritative-single-repository.md).

## Current flight baseline

```text
D435 infrared stereo ──> OpenVINS ──> uav_controller/odom_bridge ──> PX4 DDS
         │                    ^                                      │
         │                    │                                      │
         └──> uav_perception  └── uav_controller/imu_bridge <────────┘
                    │
                    v
          uav_controller flight node ──> /fmu/in/* ──> PX4 controllers

uav_bringup/hardware.launch.py owns process composition and the XRCE Agent.
PX4 owns arming authority, stabilization, failsafe, mixing and motor output.
```

The protected baseline contains D435 calibration, the effective 21 Hz
OpenVINS configuration, OpenVINS modifications, both bridges, the waypoint
controller and the hardware launch. Repository normalization may change
neither bytes nor values in those 28 protected files.

The ULog evidence establishes real takeoff detection but not stable hover. The
historical Python square-gate chain has a successful traversal record; the
current C++ obstacle-crossing chain has only build/test evidence.

## Active packages and ownership

| Package/source | Ownership | Current role |
| --- | --- | --- |
| `uav_bringup` | active | sole hardware launch and mission-profile selection |
| `uav_controller` | active | PX4 IMU/VIO bridges and the only allowed hardware control writer |
| `uav_perception` | active candidate | single rectangular obstacle detection |
| `open_vins` | active vendored dependency | NUC VIO runtime and D435 configuration |
| `px4_msgs` | active vendored dependency | exact NUC ROS 2 message definitions |
| `px4_ros2_cpp` | active vendored dependency | exact NUC PX4 ROS 2 interface library |
The archived `racing_*` and `legacy/` trees are historical evidence, not an
active build profile. Restore them in a separate checkout when reviewing old
simulation or single-gate results; never overlay them into a NUC deployment.

## Dependency ownership

The repository owns one copy of every PX4 ROS 2 interface used by flight:

```text
repository
├── src/px4_msgs                                 @ 86d8239
├── src/px4-ros2-interface-lib/px4_ros2_cpp      @ 4a3370f
└── src/open_vins                                @ 6948812 + NUC changes

container image
├── PX4-Autopilot                                @ d6f12ad (v1.17.0)
└── Micro-XRCE-DDS-Agent                         @ 155cfaa
```

There is no `/opt/px4_msgs` underlay. Inherited overlays are removed before a
clean build, and every resulting package prefix must resolve below the new
isolated install.

## 2026 target additions

The 2026 rules require random-course, onboard perception and five obstacle
behaviours. New functionality is added around the frozen baseline in this
order:

```text
uav_perception
├── obs1 square gate detector
├── obs2 round gate detector
├── obs3 double-gate detector/tracker
├── obs4 upper/lower opening detector
└── obs5 colour flag detector/tracker
             │ timestamped observations with confidence and TTL
             v
uav_course_manager (new)
├── qualifier/final ordered course state machine
├── 30 s takeoff and 300 s mission watchdogs
├── retry/skip/abort policy
└── landing-zone completion policy
             │ one validated mission intent
             v
uav_controller
├── single /fmu/in/* writer
├── frozen hover/legacy-gate profiles
├── guarded obstacle handlers
└── stale perception/VIO => hold, land or abort; never blind forward motion
```

The course manager and obstacle handlers must use live observations rather
than fixed 2025 coordinates. The flip manoeuvre in obs4 is isolated behind a
separate trajectory contract and cannot be enabled until the rule
interpretation and attitude envelope are accepted.

## Build target

The repository builds only the NUC dependency closure ending at
`uav_bringup`: sequential packages, bounded compiler jobs, a fresh prefix and
the baseline guard. Historical donor and simulation code is recoverable from
`archive/racing-donor-20260814`, but it is not part of package discovery.

Root `pytest` collects only repository tools. ROS package tests run through
`colcon test` in the isolated prefix, preventing immutable evidence from
polluting collection.

## Migration and flight gates

The new repository can replace the live NUC checkout only after all gates pass:

1. **Source integrity:** active baseline and dependency hashes verify; archived
   donor material is checked against its separate archive hash.
2. **Clean build:** all eight NUC packages build from only ROS Humble in a new
   prefix; no stale executable appears.
3. **Static/runtime contract:** one XRCE owner, one `/fmu/in/*` writer, launch
   defaults do not auto-arm, and all configs resolve inside the candidate.
4. **Replay:** retained bags exercise VIO, perception, timeout and abort paths
   without publishing unsafe commands.
5. **Propeller-off NUC:** D435, IMU, OpenVINS, DDS, MAVLink and emergency
   boundaries pass with bounded CPU/memory and complete evidence capture.
6. **Tethered/low hover:** stable takeoff, hover, land and emergency takeover;
   no VIO reset, failsafe or missing logs.
7. **Obstacle progression:** align, square gate, round gate, qualifier, then
   final obstacles. Each level needs repeated success before the next.
8. **Deployment:** copy a reviewed commit into a sidecar checkout and switch an
   explicit deployment pointer. Never overwrite the rollback workspace.

Build, unit test, simulation and disarmed communication are distinct evidence
levels. Only the designated physical-flight acceptance can establish successful
flight.
