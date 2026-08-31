# ADR-005: Finalize optimizer output as one structural global spline

## Status

Accepted; implementation is staged and remains non-executable until the
continuous and evidence-bound proof layers are complete.

## Date

2026-09-01

## Context

ADR-004 isolated the pinned GCOPTER `MINCO_S3NU` core behind a project-owned
candidate API. Its first adapter converts every local power polynomial to an
independent binary64 Bernstein piece. The resulting coefficients satisfy the
MINCO join equations to a small numerical residual, but they do not satisfy the
legacy trajectory type's exact-dyadic join contract. The existing pre-gate
checker correctly rejects that candidate.

Changing the exact check to an empirical epsilon is not acceptable. A nonzero
position, velocity, or acceleration jump introduces an impulsive derivative
that is absent from the piece-interior dynamics bounds. Shared join metadata is
also insufficient when sampling and proof still consume independently rounded
pieces.

Two structural alternatives were reviewed:

1. Reconcile position, velocity, acceleration and jerk at every join, then
   rebuild translation as degree-seven Hermite pieces and yaw as degree-five
   Hermite pieces. This is backend-neutral and can be safe when the shared jets
   are the semantic trajectory rather than metadata.
2. Finalize into one global non-rational degree-five B-spline. With simple
   internal translation knots it is structurally C4; with triple internal yaw
   knots it is structurally C2. This preserves the function space of fixed-time
   `MINCO_S3NU` more directly and does not require a new translation degree.

The second option is selected for the fixed MINCO path. The first remains a
possible backend-neutral representation for future maneuver classes, but it is
not needed to make this backend safe.

## Decision

Add a new canonical global quintic B-spline trajectory without changing the
legacy `CanonicalPiecewiseTrajectory` contract.

For `N` positive time spans, the fixed representation profile is:

- one shared, strictly increasing binary64 break clock with `N + 1` entries;
- a clamped degree-five translation knot vector with each internal break
  appearing once and `N + 5` three-dimensional control points;
- a clamped degree-five yaw knot vector with each internal break appearing
  three times and `3N + 3` scalar control points;
- unwrapped yaw over the same physical time domain as translation;
- no rational weights and no caller-supplied continuity flag.

The representation also stores the binary64 velocity, acceleration, yaw-rate
and yaw-acceleration control nets produced by the fixed derivative-control
recurrence and narrowing policy. `sample_at()` consumes those stored nets. They
are therefore part of the representation profile, not a disposable cache or
an independently reconstructed consumer view. Position and yaw remain the
original global splines; derivative command fields are the stored global
derived splines after narrowing.

The representation profile additionally identifies the compile-time
`long double` format and `FLT_EVAL_METHOD`. Construction and sampling require
IEC-559 binary64, round-to-nearest, gradual underflow and a build without
fast-math; the current x86 implementation checks FTZ/DAZ in MXCSR. An
unsupported compile-time profile or changed runtime mode fails closed. This
environment check is necessary but is not itself an evaluator-error proof.

The global knot vector and control net are the only trajectory authority.
Sampling, logging and proof must consume that object. Per-span Bernstein or
derivative control nets may be generated as proof data, but they must not become
an independently executed trajectory.

The fixed-time translation finalizer solves the square B-spline constraint
system containing endpoint PVA and all interior positions. It uses a
nondimensionalized clock and validates the realized physical constraints after
solving. The yaw finalizer solves PVA at every break on the triple-knot yaw
space. Rank, numeric-quality or work-limit failure is an adaptation failure,
not proof that the requested route is infeasible.

The legacy independent-Bernstein candidate and its exact C3/C2 join check stay
unchanged. No representation automatically outranks the other; only a sealed
proof product can be selected later.

## Structural and numeric proof obligations

Construction must validate, rather than trust, all of the following:

1. finite control values and break times;
2. a zero local start, strictly increasing nonzero spans, finite total duration
   and bounded piece/control counts;
3. the fixed degree, clamped endpoints, exact control-count relations and fixed
   internal multiplicities;
4. one physical time mapping for translation and yaw;
5. deterministic span selection at an exact internal break and at the terminal
   endpoint;
6. finite evaluation of position, velocity and acceleration across the whole
   admitted numeric domain.

The continuous checker must independently enclose the stored binary64 command
control nets and all additional derivatives it needs using outward-rounded
arithmetic. It must also bound the kinematic consistency residual between the
original position/yaw splines' mathematical derivatives and the stored
velocity/acceleration/rate fields. Each positive knot span is checked against
one admitted convex corridor member. Speed, acceleration, jerk, yaw rate and
yaw acceleration bounds include arithmetic enclosure; repeated-knot zero
denominators, cancellation, overflow or exhausted work budgets fail closed.
Structural continuity does not by itself prove corridor, dynamics, braking,
ordered passage, evidence freshness or execution authority.

Floating evaluator error, the fixed long-double-intermediate-to-binary64
narrowing, toolchain floating-point behavior and any allowed FTZ/DAZ/FMA
difference must be enclosed by the trajectory proof profile or included in the
later tracking/clearance budget. A proof for the ideal mathematical spline
cannot authorize execution through different stored command fields or a
different sampled representation.

## MINCO boundary

MINCO remains a private candidate/optimization implementation. Eigen, GCOPTER
types, local power coefficients and upstream commit identifiers do not enter
the canonical spline API. Generator provenance belongs to the candidate;
representation provenance belongs to the trajectory.

The first global-spline MINCO profile will:

1. retain the pinned solver as a compatibility and candidate-quality check;
2. finalize the same endpoint/interior constraints in the structural B-spline
   basis;
3. compare the two mathematical candidates within a bounded diagnostic
   tolerance without treating that tolerance as a continuity proof;
4. run all safety checks on the final global spline only.

This separation permits a later optimizer or planning library to be swapped in
without changing the canonical sampling and certification contract.

## Migration gates

The global spline path remains unavailable to a planner selector until all of
these are complete:

1. canonical global representation and adversarial construction/sampling
   tests;
2. fixed MINCO-to-global finalization with independent residual checks;
3. structural and outward continuous corridor/dynamics witnesses;
4. ordered gate-passage and terminal braking/turn-space proof binding;
5. bounded replay and runtime/resource measurements;
6. shadow publication and SITL;
7. NUC and real-flight integration only after the hardware is available.

No step in this ADR authorizes control publication or flight.
