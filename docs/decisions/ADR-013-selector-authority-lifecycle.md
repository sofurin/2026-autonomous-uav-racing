# ADR-013: Selector authority lifecycle and anti-replay

- Status: Accepted
- Date: 2026-09-01

## Context

Sealed snapshots and robust row inference did not by themselves make selector
authority transactional. A same-provenance mission reset could discard the
snapshot cursor and replay an older batch. An allocation failure after cursor
admission could leave prior crossing authority usable. Rebinding overwrote the
old track ID, so an earlier alias could later be mistaken for another gate.
Freshness and crossing leases also included their numeric upper endpoint.

Fresh review exposed a separate ordering failure: after accepting one crossing,
replaying an otherwise admissible old snapshot could present the next slot with
an earlier `ready_since` time and accept a crossing event timestamped before the
previous slot's crossing.

## Decision

- `SerpentineGateSelector` is a single-instance authority object. Copy and move
  construction and assignment are deleted.
- `select()` admits a valid snapshot into the monotonic high-water before any
  inference operation that may allocate. Every exception after admission is
  caught, current crossing authority is revoked, and `ResetRequired` is latched;
  the admitted high-water is never rolled back. `select()` is `noexcept`.
- Resetting a mission with the same tracker source, world epoch, and monotonic
  clock epoch retains the prior cursor as an exclusive floor. The first accepted
  batch must have a strictly greater revision and nondecreasing time. It also
  retains the accepted-crossing timestamp watermark.
- One tracker source cannot change its world-frame epoch. Its monotonic-clock
  epoch may stay equal or strictly increase, never decrease. Switching tracker
  instances requires a globally new source ID; the old source is placed in a
  fixed retired set and can never be selected again by that selector. The
  retired-source limit defaults to eight and has a hard cap of 64. A genuinely
  new source or strictly newer clock namespace may clear numeric time/cursor
  floors because old snapshots then fail the full snapshot provenance check.
- Losing the required strict floating-point runtime profile latches
  `ResetRequired`. Restoring the process rounding controls cannot silently
  reactivate old authority.
- Each planned slot retains its acquisition ID and every later resolved alias in
  a fixed-capacity array. The configured alias limit is in `[1, 16]`; exhausting
  it latches `ResetRequired` rather than forgetting an old identity. Future-slot
  reservation checks every retained alias.
- A crossing retires one value containing the logical slot, all aliases, and the
  immutable acquisition center enclosure. Retirement storage is reserved for
  the complete configured course at construction, and the crossing commit path
  performs no allocation. The total configured course is hard-capped at 64
  slots; the current six- and future nine-gate profiles use the same code below
  that bound.
- A retired alias is excluded for the rest of the mission. A new ID is also
  excluded whenever its center-error ball can overlap the completed exclusion
  radius around the retired acquisition enclosure. The test uses a conservative
  no-square-root distance lower bound, so uncertainty cannot create a false
  non-overlap.
- Track freshness and crossing validity are half-open. A time equal to the
  conservative deadline is stale. Nonfinite or unprovable deadline arithmetic
  cannot produce a target.
- Accepted crossing timestamps are strictly increasing. The next target's
  `ready_since` lower bound is at least the previous accepted crossing time, and
  a later slot rejects crossing timestamps less than or equal to that watermark.
  Snapshot idempotence therefore cannot reorder mission progress.
- `confirm_crossing()` is `noexcept` and reports `CrossingResult::ResetRequired`
  whenever the selector is latched or an internal no-throw invariant is broken.

## Consequences

An old detector identity, stale batch, retired tracker source, allocation
failure, restored rounding mode, or out-of-order accepted crossing event can no
longer regain selector target authority. Fail-closed conditions require an
explicit reset and, for the same provenance, a genuinely newer sealed batch.

The fixed resource bounds are configuration limits, not compiled course
geometry. Gate coordinates, heights, shapes, and the number of gates in each leg
remain runtime data.

## Remaining boundary

`VerifiedGateCrossing` is still a public boolean-bearing offline seam and does
not bind tracker source, clock epoch, snapshot revision, geometry revision,
selector generation, or a geometric plane-crossing witness. Consequently, an
old proof can still collide after a legitimate new source restarts track IDs, or
after a reset when that proof was never previously accepted into the timestamp
watermark. `SerpentineTarget` is not yet a sealed `OrderedPassageIntent`. The
physical initial course-axis error also remains outside `CourseFrame`. None of
these selector results is controller or flight authority.
