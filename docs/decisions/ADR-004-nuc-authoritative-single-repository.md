# ADR-004: Use the NUC flight tree as the authoritative single-repository baseline

## Status

Accepted

## Date

2026-08-14

## Context

ADR-003 assumed that the cleaner local `racing_*` packages should become the
canonical flight architecture and that the NUC `/uav` tree was only a legacy
runtime. A fresh read-only inventory changed the evidence:

- the NUC root is a Git working tree at `2efbd3a`, with important tracked and
  untracked flight changes;
- the current source is `uav_bringup`, `uav_controller`, `uav_perception`, a
  modified OpenVINS tree, `px4_msgs 86d8239` and `px4_ros2_cpp 4a3370f`;
- the old install prefix contains executables whose source no longer exists;
- the local `racing_*` generation has useful tests and simulation code, but it
  is not the source that produced the NUC's real hardware evidence;
- the user explicitly selected the NUC structure as the authority and forbade
  changes to the preserved flight configuration.

The complete NUC source was therefore frozen under
`nuc_baseline/20260814/source`, imported into the active tree and tagged
`baseline/nuc-live-20260814`. The 28 flight-critical paths are protected by a
SHA-256 manifest.

## Decision

- This repository remains the single team product repository, but its active
  flight baseline follows the NUC package names and runtime structure.
- `src/uav_bringup/launch/hardware.launch.py` is the only current hardware
  composition entry point. The preserved launch, D435/OpenVINS configuration,
  bridge and waypoint controller files cannot be edited during repository
  normalization.
- The NUC copies of `px4_msgs`, `px4_ros2_cpp` and the required OpenVINS
  packages are vendored in the repository. They are not also fetched and
  sourced from a second `/opt` underlay.
- PX4 Autopilot and Micro XRCE-DDS Agent remain external, immutable image
  dependencies. PX4 is locked to the `v1.17.0` commit identified in retained
  ULogs.
- The default build profile selects only the dependency closure ending at
  `uav_bringup`, uses a fresh build/install/log stage and removes inherited ROS
  overlays before building.
- The former `racing_*` donor and `legacy/` trees are archived at
  `archive/racing-donor-20260814`, in Git history and in the external recovery
  archive. They are not an active build profile or deployment input.
- Old `build/`, `install/` and `log/` trees are never migration inputs. A clean
  install must not contain an executable without matching active source.
- The live NUC `/home/zjutdeus/docker_ws/uav` remains an untouched rollback
  source until the new repository passes clean build, disarmed, propeller-off,
  low-hover and mission acceptance gates.

## Alternatives considered

### Replace the NUC packages with `racing_*`

Rejected because the local generation has no equivalent current real-flight
evidence and would change multiple interfaces and launch assumptions at once.

### Keep both PX4 ROS 2 dependency sources

Rejected because `/opt/px4_msgs` and vendored packages at different commits can
shadow each other. Build success would not reveal which message definitions or
ABI a node actually uses.

### Restore submodules

Rejected because the NUC parent repository contained broken gitlinks while the
nested working trees held independent and, for OpenVINS, modified state. A
submodule update could overwrite the only complete live source.

### Delete the local `racing_*` generation without an archive

Rejected because its simulation assets, safety tests and historical
single-gate implementation remain useful evidence. The later minimal-layout
change removed it only after creating an annotated archive tag and retaining
the complete external recovery archive.

## Consequences

- Repository structure and actual hardware history now have the same source of
  truth.
- A default build cannot silently use the old NUC install or a second PX4 ROS 2
  message tree.
- The active source is intentionally conservative: new 2026 obstacle handlers
  and course orchestration are added around the frozen flight chain rather than
  by rewriting it.
- The repository is not flight-approved merely because it builds. Hardware
  approval remains staged, evidence-bound and reversible.
