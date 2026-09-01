# ADR-012: Unique robust serpentine-leg hypothesis

- Status: Accepted
- Date: 2026-09-01

## Context

ADR-011 sealed the selector input, but current-leg inference still used nominal
gate centers and selected the lowest-scoring hypothesis when more than one
geometric ordering was feasible. A high-quality detection from a future row
could therefore outrank the required current row. Nominal residual, spacing,
transition, and heading checks also did not prove that the same ordering held
for every center represented by each track's conservative error ball.

## Decision

- `CourseFrame` carries a conservative horizontal error radius for the measured
  start position. After a verified terminal-slot crossing, the latest resolved
  center and its error radius become the next leg's anchor. The immutable
  acquisition center and acquisition error remain separate and continue to
  define logical-slot rebinding.
- Every eligible gate center is projected to outward-rounded along-track and
  lateral intervals. Row-center feasibility is the intersection of the centers
  that keep each complete gate interval within the configured row residual.
- Initial-row and inter-leg lateral corridors are intersected with that robust
  row-center interval. First-gate backward allowance, anchor transition,
  adjacent spacing, and the first-to-last heading cone must hold for the whole
  propagated interval, not just for nominal centers.
- The transition check uses a conservative horizontal Manhattan upper bound.
  Projection uncertainty uses an axis L1-norm upper bound. These choices may
  reject a feasible diagonal case but cannot enlarge authorization.
- A heading cone is compared as lateral/forward slope; inverse trigonometric
  scoring is not used as an authority decision. Odd legs use the exact component
  negation of the initial computed outbound axis rather than recomputing an
  angle offset by pi.
- The selector enumerates complete hypotheses up to fixed resource limits. Zero
  robust hypotheses yields `NeedMoreEvidence`, one may become `TargetReady`, two
  or more yield `Ambiguous`, and exhausting the enumeration budget also yields
  `Ambiguous`. Quality and nominal distance never break a geometric tie.
- A nonselected track whose uncertainty can occupy the selected row and relevant
  along-track span makes the result ambiguous. Future-row details remain
  private; only the current logical target can be returned.
- Shape and height remain outside spatial order inference. They are retained on
  the resolved track for later clearance and trajectory stages.
- Authority-producing entry points require the configured strict floating-point
  build and runtime environment. Unsupported precision, rounding mode, or
  gradual-underflow controls fail closed.

## Consequences

Seeing more gates at takeoff can now help only when they support exactly one
robust current-leg ordering. Seeing a future row or an uncertain extra candidate
cannot make that row win by score. Larger perception uncertainty can increase
`NeedMoreEvidence`, `Ambiguous`, or `ReacquirePending`; the remedy is more or
better observation, not a weaker ordering rule.

The implementation is deliberately conservative for diagonal axes and exact
threshold equality. This affects availability, not the set of motions it can
authorize.

## Remaining boundary

The current `start_heading_rad` is still converted by the host math library into
the selector's canonical binary course axis. The selector proves geometry
relative to that computed axis, but a measured bound between it and the physical
course axis is not yet part of `CourseFrame`. That bound must be made explicit
before this layer can become flight authority.

ADR-013 closes the selector exception transaction, same-provenance replay floor,
rebound-alias retirement, conservative completed-gate exclusion, half-open
freshness, and cross-slot timestamp-ordering boundaries. The public
`VerifiedGateCrossing` boolean and sealed passage-intent generation remain later
boundaries. `TargetReady` remains an offline planning result, not permission to
move the vehicle.
