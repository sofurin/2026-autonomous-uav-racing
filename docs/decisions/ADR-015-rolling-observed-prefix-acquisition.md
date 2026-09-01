# ADR-015: Rolling observed-prefix acquisition with bounded track continuity

- Status: Accepted
- Date: 2026-09-01

## Context

The competition layout is ordered but its gate coordinates, heights, shapes,
and row side are not known before takeoff. A forward camera can see several
gates at range, then lose complete gate geometry as the aircraft approaches.
Requiring all three gates in a row to be simultaneously complete wastes useful
far-field evidence. Conversely, treating every newly detected box as the next
gate can skip an earlier gate, select a future row, or rewrite the course after
a crossing.

The 2026-09-01 flight bag also showed that valid detections were discarded when
another detector candidate was rejected, that the first noisy full observation
could poison a track identity, and that one close-range full-frame outlier could
erase an otherwise stable target. The MINCO solve itself took about 0.12--0.19
ms in replay, so the immediate bottleneck was admitted perception continuity,
not polynomial optimization.

## Decision

- `allow_incremental_leg_acquisition` is an explicit selector option and
  defaults to false. When enabled, one uniquely robust observed gate may create
  a one-gate prefix; later same-row, forward, spacing-compatible gates extend it
  up to the runtime `leg_gate_counts` entry. Shape and height do not determine
  order.
- An incomplete prefix may produce shadow trajectory candidates, but it cannot
  accept a crossing. The selector returns `OrderedLegIncomplete` until every
  configured slot in that leg has a uniquely ordered identity.
- Before the first crossing of a leg, a newly visible gate that is provably
  earlier than the locked prefix triggers transactional reacquisition. A newly
  visible same-row candidate also rechecks a prefix that was already full. The
  plan is replaced only when one robust ordering exists.
- After any slot in the leg is crossed, its order is immutable. New evidence
  that would require insertion or reordering revokes the active target as
  ambiguous instead of rewriting completed history.
- `sweep_lateral_sign=0` is a valid multi-leg profile. The first uniquely robust
  noninitial row infers left or right, and that result is sealed for later rows.
  Evidence supporting both sides remains ambiguous. A configured `-1` or `+1`
  retains the prior fixed-side behavior.
- A track's non-rolling identity anchor is sealed only after its first stable
  full-observation window. A geometrically consistent partial observation keeps
  the last full geometry and evidence but stays marked partial and cannot define
  a new gate. Its center and normal uncertainty participate in the consistency
  proof.
- An already confirmed track may retain its prior full geometry across a small,
  configured number of inconsistent full observations. Rejected samples never
  enter the stability window, and `geometry_held_from_prior_full_observation`
  exposes the condition. The NUC profile permits one; the generic default is
  zero. Held geometry is eligible only for an identity already locked into the
  incremental leg, never for new acquisition or rebinding to an unrelated ID.
- A full, nontruncated, depth-sufficient detector pass may contribute its valid
  surviving detections when another invariant-violating candidate was dropped.
  The rejected count and status flag must agree, and an all-rejected batch is
  still rejected. Unknown flags, insufficient depth, and truncation remain
  fail-closed.
- The NUC shadow profile uses `[3, 3]`, automatic row-side inference, and rolling
  prefixes. It remains candidate-only telemetry with no PX4/control writer.

This ADR supersedes only ADR-009's statements that the first full observation
always creates the identity anchor and that every partial observation revokes
confirmation. It also supersedes ADR-014's blanket rejection of a batch merely
because it contains a rejected candidate. All other provenance, uncertainty,
resource, ambiguity, and floating-point requirements in those ADRs remain in
force. It extends, rather than replaces, ADR-012 and ADR-013.

## Alternatives considered

### Wait for all three gates before any planning

This preserves ordering but discards useful far-field geometry and increases
latency. Rejected because rolling shadow candidates are useful as long as an
incomplete leg has no crossing authority.

### Treat each new detection as the next slot

This is fast but cannot handle a nearer gate appearing after a farther one.
Rejected because camera visibility order is not competition traversal order.

### Hard-code the second row side or gate coordinates

This simplifies inference for one classroom layout but fails randomized venue
placement and future obstacle profiles. Rejected in favor of runtime topology
plus unique robust geometry.

### Consume partial/outlier geometry as a fresh measurement

This improves apparent continuity by moving the target with unreliable data.
Rejected; only the last fully confirmed geometry may be retained, with the
degraded condition explicit and bounded.

## Consequences

“See as many, plan as many” now means “use the longest uniquely ordered,
confirmed prefix,” not “trust every visible candidate.” The prefix may grow,
rebase, or temporarily lose target authority as evidence changes. It can never
skip the configured order, turn partial geometry into a new gate, or alter a
crossed slot.

The retained 2026-09-01 bag contains at most one planning-quality gate at a
time. It verifies the one-gate prefix and continuity path, while deterministic
tests verify `1 -> 2 -> 3`, pre-crossing rebase, post-crossing immutability, and
automatic S-side selection. A new multi-gate bag and staged real flights are
still required before this shadow output can be considered for control
integration.

## Remaining boundary

This decision does not prove passage clearance, six-gate completeness,
turnaround free space, controller tracking, crossing verification, or flight
authority. MINCO candidates remain uncertified until the existing continuous
clearance, passage, braking, tracking-tube, freshness, and start-capture proofs
are completed and exercised in staged hardware tests.
