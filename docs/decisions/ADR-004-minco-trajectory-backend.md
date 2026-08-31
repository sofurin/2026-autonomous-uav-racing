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

The first project-owned numeric policy is identified as
`racing-planning-minco-s3nu-v1@gcopter-e0444f6d47b84f972ced91746b05feb36ce1fd4f`.
The `v1` portion binds the global-time nondimensionalization, represented
piece-duration ratio cap of 32, and scaled-pivot rejection policy in addition to
the pinned upstream solver. The public profile query remains available after a
failed candidate build so failure telemetry can still name the attempted
implementation.

An isolated compatibility probe compiled the pinned `MINCO_S3NU` header as C++17
against the repository host's Eigen installation without ROS 1. A two-piece,
`2.2 s` test trajectory reproduced endpoint position, velocity, and acceleration
with maximum absolute error below `3e-15`. This proves source-level compatibility
only; it does not prove corridor safety, runtime bounds, optimizer convergence, or
NUC/flight integration.

The planning boundary is:

```text
certified passage/free-space evidence and ordered mission state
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
   rate, bounded state uncertainty, state timestamp, estimator epoch, and the
   physical vehicle-instance ID. The state, active vehicle registry, and
   closed-loop motion certificate must identify the same vehicle. A requested
   gate-plane speed is accepted only when the pre-gate trajectory can reach it
   within the verified corridor.
3. Every evidence stamp contains a source-instance ID as well as a revision, so
   a producer restart cannot silently reuse an old identity. Next-leg and
   free-space evidence name the locked terminal-passage ID, passage producer
   instance, and passage revision from which they were derived. A Boolean trust
   flag or source-local revision alone is insufficient.
4. The current evidence validator performs planning-snapshot admission only. At
   that instant it may require the vehicle sample to be the authoritative latest
   sample. Nonzero planning time is expected to advance the estimator revision,
   so candidate adoption never requires that initial revision to remain latest.
   Adoption instead checks the latest sample's frame/clock, age and estimator
   health, then proves its PVA/yaw uncertainty lies inside the candidate's
   certified start-capture tube. Otherwise it replans or holds.
5. Every candidate stores the complete per-source planning stamps and closed-loop
   profile identity actually used by its proof. It has a candidate-specific
   latest start computed from trajectory duration, braking/guard time, and the
   last time each source is used. No minimum of raw source expirations is exposed
   as an execution deadline; the short-lived initial vehicle stamp is provenance
   only after the start-capture check.
6. Candidate adoption atomically acquires and revalidates immutable execution
   leases for the terminal passage, free-space corridor, motion-safety envelope and,
   only for a directional proof, next-leg preview. A later source revision does
   not by itself revoke an old snapshot that remains leased; expiry or explicit
   revocation does. A producer unable to retain old snapshots must revoke their
   leases on update. Frame/clock reset, estimator-health or tracking-tube failure
   also revokes execution. The adoption layer is intentionally not implemented
   by this admission contract; when introduced, its sealed proof must carry the
   admitted geometry coverage and prove the complete execution and guard window
   is contained in both that interval and every evidence lease. No public lease
   aggregate is execution authority. Planner status is never flight authorization.
7. The validator returns a non-forgeable admitted base product and, when valid,
   one indivisible directional product containing that same check's base,
   preview, and compound bindings. Candidate generators never consume
   producer-populated evidence directly or combine base and preview products
   from separate checks. A preview-free fallback is generated from a type that
   cannot access the preview and ends at a certified post-terminal-passage
   stop/hold witness with zero
   velocity and acceleration. Only a directional proof may use and terminate at
   a next-leg standoff. Changing or corrupting an unused preview must not change
   the base stop trajectory.
8. The first shape-independent passage proof product is
   `CertifiedPlanarPassageEvidence`, composed of a fixed-size, center-relative,
   right-handed `GuaranteedInnerPrismV1` and a `RobustPlanarSeparator`. The
   producer guarantees the prism is an inner subset of the real opening across
   all admitted perception uncertainty. Round gates use an inscribed prism,
   rectangular gates use an eroded prism, and a static irregular planar opening
   may use the same interface if its adapter can conservatively produce one.
   Raw radius, width, contour, and shape-class fields never enter the trajectory
   core. An opening that cannot supply this proof fails closed; non-passage or
   curved/high-dynamic tasks remain separate task plugins that still output the
   same canonical time-indexed motion. Ordinary obstacles remain represented by
   verified free-space corridors. The
   admission layer also enforces configured arena-coordinate and minimum passage
   scales and rejects any prism whose eight vertices are non-finite or collapse
   in the execution scalar type. Vehicle, separator, and preview coordinate
   uncertainty balls must also remain inside that numerical domain. Vehicle yaw
   and next-leg approach headings are admitted only in canonical `[-pi, pi]`
   form, and vehicle yaw uncertainty is capped at `pi`. Passage geometry carries
   no independent yaw claim: later yaw policy derives from the robust separator
   and next-leg policy. A next-leg heading cone reaching
   `pi/2` is not directionally unique and degrades to the preview-free fallback.
   The airframe, closed-loop position-tracking, and corridor-boundary uncertainty
   radii are outward-summed at admission and must remain inside the configured
   numerical length domain before any later corridor erosion.
9. Evidence validity is only an admissibility interval, not proof that geometry
   is unchanged. Passage, corridor, and preview evidence therefore carry an
   explicit half-open geometry coverage interval on the same monotonic-clock
   epoch. V1 accepts only a fixed-world region guaranteed valid at every instant
   of that interval, and requires it to cover the entire evidence interval. A
   moving-scene producer may publish a conservative fixed-world intersection,
   but V1 cannot exploit obstacle motion. Doing so later requires a separate
   time-indexed passage/corridor proof evaluated against absolute trajectory
   time; a faster update rate or fresh timestamp is not a substitute.
10. Collision and translational/yaw dynamics checks cover the same continuous
   motion object. Sampling alone is not a proof; the validator must use
   conservative subdivision or outward-rounded bounds and a conservative
   guaranteed braking deceleration.
11. Optimization failure, stale evidence, insufficient pre-gate reachability, or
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

## Implementation note: 2026-09-01

The fixed `MINCO_S3NU` constraint solver is now available only behind an
`UncertifiedMinimumJerkCandidate` adapter. Eigen and the attributed upstream
slice remain private. The adapter feeds nondimensionalized durations to the
solver, then converts its ascending local-power rows into the canonical
normalized Bernstein representation. The existing zero-terminal baseline
remains unchanged.

Before the private solve, V1 nondimensionalizes time by the largest represented
piece duration and rejects a piece-duration ratio above 32. The retained
no-pivot LU also rejects an active-row scaled pivot at or below the square root
of binary64 epsilon. These are bounded candidate-quality gates, not a condition
number proof or a trajectory safety certificate.

This is intentionally not yet a selectable execution backend. A representative
non-uniform multi-piece result is numerically C4, but independent binary64
conversion does not satisfy the current exact-dyadic C3 join witness. The
existing pre-gate checker therefore rejects it with `JoinContinuityRejected`.
The next gate is a join-shared representation or a conservative bounded-residual
continuity contract tied to the closed-loop certificate. An empirical epsilon
check is not sufficient, and no MINCO candidate may be adopted before that gate
is implemented and independently tested.
