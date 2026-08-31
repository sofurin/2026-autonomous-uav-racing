# ADR-006: Prove global-spline continuous ranges before evidence adoption

## Status

Accepted for the local mathematical proof layer. This decision does not make a
trajectory selectable or executable.

## Date

2026-09-01

## Context

ADR-005 introduced one global quintic B-spline as the structural trajectory
authority. Its position and yaw fields use the original control nets. Velocity,
acceleration, yaw-rate and yaw-acceleration fields use deterministic binary64
control nets derived and narrowed during construction.

The ideal non-rational B-spline lies in the convex hull of the controls active
on each positive knot span. That fact alone is not a proof about the current
sampler. The fixed De Boor evaluator clamps every coordinate independently at
every interpolation level before narrowing its result. Each returned coordinate
remains between the corresponding active-control extrema, but the combined
three-dimensional value need not remain in the vector convex hull after
floating-point rounding and coordinate-wise clamping.

The stored derivative fields also differ slightly from the exact derivatives
of the original position and yaw splines. Certifying only the ideal derivative
control nets would therefore prove a different object from the fields exposed
by `sample_at()`.

## Decision

Add a global-spline continuous range checker with a private-construction proof
product. It remains independent of the legacy per-piece Bernstein witness.

The checker owns and binds:

- a deep copy of the immutable global spline and its representation profile;
- exact sampler-realized required start and terminal knots;
- the complete supplied convex-corridor union and the selected member index for
  every positive span;
- independent physical requirements and hard work limits;
- ideal-spline, stored-field and consistency bounds;
- a project-owned certifier profile.

No borrowed trajectory, corridor, span or pointer is retained.

The stored-acceleration-field-rate limit and ideal-position-jerk limit are
separate inputs. Neither one claims to bound command jerk after floating-point
sampling, publication, sample/hold, interpolation, control or actuation.

### Ideal derivative enclosures

Starting from singleton intervals for the original binary64 controls, the
checker constructs translation derivative nets through order three and yaw
derivative nets through order two. Every subtraction, positive multiplication
and positive division is rounded outward. Knot differences are also intervals;
a non-positive lower denominator, overflow, non-finite value or unsupported
numeric environment fails closed.

For degree five and derivative order `r`, the fixed recurrence is

```text
D[r][i] = (6-r) * (D[r-1][i+1] - D[r-1][i])
           / (U[i+6] - U[i+r])
```

The actual stored velocity, acceleration, yaw-rate and yaw-acceleration
controls must lie inside their independently reconstructed ideal enclosures.
Their residual control intervals are bounded separately. Stored acceleration
controls are differentiated once more to bound the rate of the stored
acceleration field; this is kept distinct from ideal position jerk.

### Returned-field range enclosure

For each span and each sampled vector field, the checker forms the axis-aligned
box of the controls active on that span. The fixed sampler's coordinate-wise
clamp and round-to-nearest narrowing keep every successfully returned component
inside that box. Vector magnitudes use an outward norm of the box's maximum
absolute components. Scalar yaw fields use outward maximum-absolute bounds.

The certifier translation unit has its own compile-profile check; checking the
sampler library alone cannot detect unsafe options applied only to the interval
code. The supported certifier profile requires IEC 60559 binary64,
`FLT_EVAL_METHOD == 0`, round-to-nearest, gradual underflow, no fast-math and no
floating-point contraction. The vector norm and clearance proof also bind the
platform contract that binary64 `sqrt` is correctly rounded under the selected
mode, followed by one outward `nextafter` step. CMake explicitly compiles the
certifier with `-fno-fast-math -ffp-contract=off` on GNU/Clang and `/fp:strict`
on MSVC and defines a private strict-profile build marker only in those
configured branches. Unknown compilers and any runtime or compile-profile
mismatch fail closed.

This box is deliberately more conservative than the ideal vector-control
convex hull. It prevents a slanted half-space from being certified using only a
property that the actual coordinate-wise sampler does not preserve.

For a half-space `n dot p <= b`, the checker outward-bounds the maximum
projection of the returned-position box and adds
`clearance * outward_norm(n)`. A span is admitted only when one whole corridor
member contains that bound for every one of its half-spaces. Normal vectors do
not need to be unit length.

### Status and scope

A built range witness proves returned-position corridor containment and the
specific derivative fields and relationships enumerated by its bounds under
the named representation/numeric profile. It does not publish an unwrapped-yaw
angle range. If `sample_at()` ever returns no value, a future executor must
fail-stop; this checker does not provide an alternate command.

A failed result exposes work counters but no bounds. Only the privately
constructed, non-empty witness carries final certified bounds.

Candidate rejection, resource exhaustion, a numerical enclosure failure or an
unsupported profile is an unknown/conservative outcome, never proof that the
route is infeasible.

The proof product contains no perception provenance, world-frame epoch,
freshness, ordered gate passage, braking or turn-space completeness, controller
compatibility, adoption generation, revocation or execution lease. A future
controller must accept only a distinct sealed adoption type that consumes all
of those layers; it must not accept this witness or the generic trajectory
directly.

## Consequences

- The first checker can reject a safe curved path whose active-control box is
  too wide for a narrow or oblique corridor. This is a safe conservative
  rejection, not infeasibility.
- Bounded interval De Boor subdivision may later tighten the enclosure without
  changing the executed representation. Any such algorithm requires a new
  certifier profile and hard work budget.
- ADR-007 introduces canonical strong content identities before the
  ordered-passage and adoption boundaries. The proof product continues to own
  immutable values; the digest supplements that ownership when later layers
  compose exact snapshots and does not confer execution authority.
- Replay, resource benchmarking, SITL shadow publication and hardware work
  remain separate later gates.
