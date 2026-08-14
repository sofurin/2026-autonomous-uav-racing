# ADR-003: Separate the canonical repository from the legacy NUC runtime

## Status

Superseded by ADR-004

## Date

2026-08-13

## Context

The NUC currently flies from `/home/zjutdeus/docker_ws/uav`. That workspace
contains non-Git `uav_*` packages, a modified OpenVINS checkout and a local
PX4 ROS 2 interface underlay. A separate, dirty checkout of this competition
repository also exists on the NUC, but it does not represent either the current
flight source or the latest canonical repository state.

The canonical repository started with a cleaner six-package `racing_*`
architecture and passed an isolated NUC candidate build. The former
`uav_controller` bridge responsibilities have now moved into owned packages:
IMU adaptation lives in `racing_camera`, while guarded visual odometry lives in
the new seventh package, `racing_localization`. The PX4 ROS 2 interface revision
is pinned, but the exact OpenVINS source is still unavailable through
`dependencies.repos`. Treating the candidate as independently deployable would
therefore still hide a dependency on the legacy underlay.

Stage-0 work also produces snapshots, Git bundles, build roots, logs and local
probe scripts. Mixing those artifacts into the source tree makes Git status and
architecture reviews misleading even though they are not product code.

## Decision

- This Git repository is the only canonical location for new team-owned
  product code and target architecture documentation.
- `/home/zjutdeus/docker_ws/uav` is a frozen legacy hardware baseline until the
  migration gates in `docs/architecture.md` pass. It is not a place for new
  architecture work.
- The old NUC competition checkout is not used for deployment. New candidates
  are transferred as verified Git commits/bundles into isolated sidecar
  checkouts.
- `stage0_*`, `.codex_tmp/`, `tmp/`, `test_results/` and `output/` are evidence
  or scratch locations, never runtime dependencies.
- No package is renamed or copied merely to make the trees look similar.
  Required OpenVINS and bridge behavior must be migrated behind explicit ROS 2
  interfaces and verified incrementally. The bridge migration is complete at
  build/test level; hardware acceptance remains separate.
- The flight entry point remains on the legacy stack until the canonical image
  owns every runtime dependency and passes disarmed plus flight acceptance.

## Alternatives considered

### Promote the current NUC `/uav` workspace as the main repository

Rejected because its team packages are not Git repositories and its OpenVINS
state is modified. It can be frozen accurately, but it cannot provide normal
review, dependency or rebuild guarantees in its current form.

### Deploy the old NUC competition checkout

Rejected because the audited checkout is dirty, behind the canonical branch
and has inconsistent VIO contract expectations.

### Immediately replace the legacy runtime with `racing_*`

Rejected because the successful candidate build sourced the frozen legacy
underlay. Build success does not prove independent reproducibility or flight
safety.

### Vendor every upstream repository into this repository

Rejected for PX4, `px4_msgs` and XRCE Agent because immutable upstream commits
are sufficient. The PX4 ROS 2 interface library is also pinned upstream;
OpenVINS still needs a controlled revision or a deliberately scoped migration.

## Consequences

- Architecture discussions have one named source of truth.
- Audit evidence remains recoverable without appearing as product source.
- The repository can stay clean while local bags, builds and probes are kept.
- The legacy bridge copies remain only in frozen audit snapshots; canonical
  launches no longer depend on `uav_controller`.
- Stage 0 is not complete merely because both stacks build; deployment changes
  require the explicit migration and flight gates.
