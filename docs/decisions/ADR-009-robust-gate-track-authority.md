# ADR-009: Robust gate-track geometry authority

- Status: Accepted; partially superseded by ADR-015
- Date: 2026-09-01

## Context

The original tracker set `confirmed` after a configured count of complete
observations and replaced the track center and normal with every new sample.
With a 0.75 m association radius, samples at 0.0, 0.7, and 1.4 m could therefore
walk one identity across the scene and still become confirmed. Greedy nearest
association could also pick one identity when measurement uncertainty made two
matches possible.

This is unsafe input to ordered planning: sealing an unstable or ambiguous
track would only preserve the wrong target more reliably.

## Decision

`GateTrackManager` now treats `confirmed` as temporary geometry authority:

- every observation must explicitly carry finite, nonnegative center and
  sign-invariant plane-axis angular uncertainty; omitted bounds are invalid;
- plane axes are normalized and `n`/`-n` are equivalent at tracking time;
- confirmation requires a bounded recent window of consecutive complete
  observations whose individual and pairwise uncertainty sets fit configured
  center and angular limits;
- the first complete observation also creates immutable center and
  sign-invariant plane-axis identity anchors. Exceeding either anchor bound
  permanently revokes confirmation for that source-local ID, so a sequence of
  individually small rolling updates cannot walk an ID through the scene;
- a partial observation or an association ambiguity revokes confirmation;
- a recent-window stability failure restarts the window from the newest
  complete sample. A later stable sequence may reacquire only if the immutable
  identity anchors were never exceeded;
- shape is the latest detector classification, not an association identity.
  Cross-shape observations share the same ambiguity checks and cannot create a
  duplicate physical identity merely because a classifier label changed;
- the tracker is compiled without contraction/fast-math and admits updates
  only under the inspected binary64 profile: x87 round-to-nearest, SSE
  round-to-nearest, and DAZ/FTZ disabled. Unsupported or changed environments
  fail closed;
- center upper bounds use an outward-rounded L1 envelope that encloses
  Euclidean distance; possible-match lower bounds use a conservative L-infinity
  separation. Plane-axis bounds use sign-invariant sine/chord enclosures rather
  than trusting inverse-trigonometric library rounding;
- association builds the graph of every match that is possible under both
  uncertainty balls. A track updates only when the graph is unique and the
  worst-case separation is still inside the association radius. Otherwise the
  connected ambiguity component is revoked and no duplicate ID is created;
- each geometry/authority change increments `geometry_revision`.

The recent window has a hard implementation cap of 64 samples. Track IDs remain
source-local association labels, not permanent identities of physical gates.
The ordered selector must still bind world/clock/source epochs, lock geometry,
bound rebinding, and revoke stale generations.

## Consequences

- “Confirmed” no longer means merely “seen N times.” Consumers can use the
  published conservative geometry envelope only while `confirmed` is true.
- Shape labels remain an adapter concern; the trajectory layer continues to
  consume guaranteed inner passage geometry rather than circle/rectangle
  classes, preserving extension to other obstacle types. Adding a detector
  class still requires explicitly admitting it at this tracker boundary.
- This change does not provide tracker-source provenance, a sealed snapshot,
  an ordered target intent, a passage proof, or flight authority.
- ADR-010 adds bounded stamped ingress, sealed snapshots, and explicit clock
  rollback/restart handling. Before hardware use, the perception and transform
  producers must still supply calibrated conservative uncertainty rather than
  test-only zero values, and the boot-persistent namespace authority described
  there must be integrated.
