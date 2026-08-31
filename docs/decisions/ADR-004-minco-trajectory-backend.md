# ADR-004: Adapt MINCO as the continuous trajectory backend

## Status

Accepted

## Date

2026-08-31

## Context

The repository already owns the competition-specific parts of planning:

- confirmed-gate tracking and fail-closed serpentine ordering;
- explicit gate-crossing authority and completed-gate exclusion;
- ROS 2 Humble/PX4 integration on an x86_64 NUC;
- a conservative pair of quintic segments for one-gate crossing.

The latest retained flight evidence used a `0.4 m/s` gate crossing speed and
very conservative visual-alignment corrections. The immediate problem is robust
ordered completion, not aggressive SE(3) racing.

An experimental terminal-turn planner mixed three incompatible trajectory
representations: a private cubic Bezier for curvature, a sampled polyline for
collision checks, and downstream quintic/PX4 setpoints for execution. An
adversarial review found that this cannot support a single continuous collision
and dynamics argument. The experiment is therefore not a controller-integration
candidate.

The official projects considered were:

- [GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER) and its
  [MINCO paper](https://arxiv.org/abs/2103.00190);
- [Fast-Racing](https://github.com/ZJU-FAST-Lab/Fast-Racing) and its
  [paper](https://arxiv.org/abs/2105.10276);
- [EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner) and its
  [ROS 2 branch](https://github.com/ZJU-FAST-Lab/ego-planner-swarm/tree/ros2_version);
- [mav_trajectory_generation](https://github.com/ethz-asl/mav_trajectory_generation).

MINCO is a sparse continuous polynomial trajectory representation and gradient
mechanism. It is not a route planner, gate-ordering system, free-space mapper, or
flight-authority component. GCOPTER adds corridor-constrained optimization but
its released runnable example is ROS 1/catkin and uses OMPL for a generic path
front end. Fast-Racing is also a ROS 1 global-map/AirSim stack and is GPLv3.
EGO-Planner is a useful local-replanning reference, but importing its mapping and
planning stack would add PCL/VTK, DDS, ROS-version, and GPL coupling before the
project has a verified local free-space source.

## Decision

Keep the project-specific planning hierarchy and adapt only the smallest useful
MINCO/GCOPTER backend core into the ROS-independent `racing_planning` package.
The initial compatibility target is upstream GCOPTER commit
`e0444f6d47b84f972ced91746b05feb36ce1fd4f`; imported files must retain their MIT
notices and be recorded in the dependency lock.

An isolated compatibility probe compiled the pinned `MINCO_S3NU` header as C++17
against the repository host's Eigen installation without ROS 1. A two-piece,
`2.2 s` test trajectory reproduced endpoint position, velocity, and acceleration
with maximum absolute error below `3e-15`. This proves source-level compatibility
only; it does not prove corridor safety, runtime bounds, optimizer convergence, or
NUC/flight integration.

The planning boundary is:

```text
gate evidence and ordered mission state
  -> maneuver/corridor constraints
  -> continuous MINCO candidate trajectory
  -> independent continuous collision, dynamics, freshness, and budget checks
  -> time-indexed samples for the existing PX4 control boundary
```

The following rules are mandatory:

1. One time-indexed motion object is used for optimization, validation, logging,
   and controller sampling. It contains the translational piecewise polynomial
   and a yaw schedule on the same clock. A sampled waypoint list is diagnostic
   output only.
2. The head state includes measured position, velocity, acceleration, yaw, yaw
   rate, bounded state uncertainty, state timestamp, and estimator epoch. A
   requested gate-plane speed is accepted only when the pre-gate trajectory can
   reach it within the verified corridor.
3. Next-leg geometry carries its own unique-evidence identity, revision, world
   epoch, and validity interval. Both it and the free-space corridor name the
   locked terminal-gate ID and terminal-gate revision from which they were
   derived. A Boolean trust flag is insufficient.
4. Every candidate is bound to its input revisions and has a latest start time.
   Downstream code must compare those dependencies with authoritative current
   frame, clock, and source-revision registries before each use; planner status
   is never flight authorization.
5. Until a continuation beyond the next-leg standoff has been verified, the
   candidate terminates there at zero velocity and acceleration. It cannot coast
   through the next gate on preview data.
6. Collision and translational/yaw dynamics checks cover the same continuous
   motion object. Sampling alone is not a proof; the validator must use
   conservative subdivision or outward-rounded bounds and a conservative
   guaranteed braking deceleration.
7. Optimization failure, stale evidence, insufficient pre-gate reachability, or
   exhausted time/work budget returns a bounded stop/hold requirement, not an
   unchecked directional trajectory.

Fast-Racing is used as a problem-formulation and benchmark reference only. Its
source is not copied into this Apache-2.0 repository. EGO-Planner/Fast-Planner may
inform a later D435 local-map adapter, but neither is the current trajectory
backend.

## Alternatives Considered

### Continue the custom Bezier/polyline turnaround prototype

- Advantage: small and dependency-free.
- Rejected: collision, curvature, and execution refer to different paths;
  nonzero-speed polyline corners and sampled curvature cannot establish the
  required continuous safety properties.

### Import all of GCOPTER

- Advantage: includes MINCO, optimization, corridor generation, and a global
  example.
- Rejected: the example is a ROS 1/catkin/OMPL application and does not understand
  ordered semantic gates. Porting the entire node would duplicate existing
  mission and control boundaries.

### Import Fast-Racing

- Advantage: closest published open-source drone-racing baseline and already
  uses a MINCO/GCOPTER-derived backend.
- Rejected: ROS 1, global-map/AirSim assumptions, optional CUDA, and GPLv3 make it
  a poor direct dependency for the current ROS 2/PX4 repository.

### Import EGO-Planner or Fast-Planner

- Advantage: mature fast local replanning from depth/point-cloud maps.
- Rejected for this phase: substantial mapping/runtime coupling, GPLv3, and no
  native understanding of ordered gate authority. Their collision front ends can
  be evaluated later after a conservative free-space representation exists.

### Import mav_trajectory_generation

- Advantage: Apache-2.0 polynomial generation and recursive feasibility checks.
- Rejected as the primary backend: its official integration targets older ROS 1
  releases and its optimization boundary is less aligned with corridor and time
  optimization than MINCO. Its feasibility-checking ideas remain useful prior
  art.

## Consequences

- `racing_planning` will gain Eigen and a pinned, attributed MINCO compatibility
  layer after an isolated build/benchmark spike.
- The unsafe waypoint prototype will not be connected to ROS or PX4 and will not
  be committed as executable planning authority.
- The project still must implement semantic safe-corridor construction from
  verified gate/free-space evidence; MINCO does not solve perception or ordering.
- A simple zero-terminal-state polynomial remains the conservative fallback while
  flowing turns are optimized incrementally.
- The legacy single-segment duration helper remains a bounded candidate search.
  Search-budget exhaustion is not an infeasibility proof and must fail closed or
  be handed to the MINCO optimizer.
- NUC deployment is gated by deterministic unit tests, bag replay of pre-gate
  reachability, bounded runtime measurements, SITL, and retained shadow logs.

## Verification Gates

1. Compile the pinned MINCO core against the repository's Ubuntu 22.04, ROS 2
   Humble, C++17, and Eigen environment without ROS 1.
2. Prove endpoint position/velocity/acceleration continuity and deterministic
   failure on invalid or singular inputs.
3. Validate the same continuous trajectory against corridor, derivative, braking,
   evidence-freshness, and total-work budgets.
4. Replay retained flight state to show that the gate-plane speed cap is reachable
   before the terminal gate.
5. Run shadow publication and SITL before any hardware-control integration.
