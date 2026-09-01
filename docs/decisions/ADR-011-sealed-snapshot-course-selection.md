# ADR-011: Sealed-snapshot course selection boundary

- Status: Accepted
- Date: 2026-09-01

## Context

The serpentine selector previously accepted a raw track vector plus separately
supplied time and world-frame epoch. That public API could bypass ADR-010,
combine tracks with unrelated provenance, or replay an older vector under a
newer timestamp. Active-slot rebinding also used nominal XY distance, allowing
an exact track ID to bypass a large height change or an uncertainty ball that
extended outside the locked target radius.

## Decision

- The selector's only public observation entry point is
  `select(const GateTrackSnapshot &)`. Raw track processing remains a private
  implementation helper and the provenance-less manager diagnostic vector is
  not an admissible selector input.
- `CourseFrame` fixes the expected nonzero tracker source instance, world-frame
  epoch, and monotonic-clock epoch. A stream mismatch latches `ResetRequired`
  and explicit mission reset is required before selection can resume.
- A moved-from or otherwise invalid snapshot revokes current target authority
  and returns `InvalidInput`, but does not by itself assert that the configured
  stream changed.
- Batch revisions and snapshot times may advance together or a later revision
  may share the same time. Replaying the identical revision/time pair is
  idempotent. Revision rollback, time rollback, or one revision appearing at a
  different time latches `ResetRequired`.
- Eligible tracks must carry nonzero geometry revisions and finite,
  nonnegative center and plane-axis error bounds.
- Active-slot rebinding uses full three-dimensional center distance. A track is
  certainly compatible only when its entire current center-error ball lies
  inside the configured locked-center radius. An error ball that merely
  intersects the radius remains possible but cannot be selected; any second
  possible candidate or possible overlap with a reserved future slot is
  ambiguous.
- Once a logical slot rebounds to a new track ID, that fact remains attached to
  the slot so retrying the same sealed batch does not change authority meaning.
- Only the current target remains public. Future row tracks stay private to the
  inference implementation.

## Consequences and remaining boundary

This closes the raw-vector, mixed-stream, two-dimensional rebind, and exact-ID
bypass paths. It does not yet make current-row inference robust: row residual,
spacing, transition, heading, and hypothesis ranking still use nominal XY
centers, and the score margin can still choose between multiple geometrically
feasible hypotheses. The next decision must propagate conservative center
balls through those constraints and require a unique robustly feasible ordered
hypothesis.

`VerifiedGateCrossing` also remains an explicit offline seam: its public boolean
does not bind tracker source, clock epoch, batch/geometry revision, selector
generation, or a geometric crossing witness. Neither `TargetReady` nor an
accepted test crossing is vehicle-motion authority.
