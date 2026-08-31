# ADR-010: Sealed gate-track snapshots and stamped ingress

- Status: Accepted
- Date: 2026-09-01

## Context

Passing a raw `vector<GateTrack>` together with separately supplied time and
frame values permits data from different tracker instances, world frames, or
clock epochs to be mixed accidentally. Stamping only the output is also
insufficient: after a clock reset, an old observation batch already waiting in
a queue could otherwise be relabeled with the new epoch when it is delivered.

Unbounded detector batches, live-track growth, and partially applied updates
are unsuitable inputs to ordered planning. A copied old snapshot must remain
self-identifying, while a moved-from snapshot must fail closed.

## Decision

- Every manager is constructed with a nonzero tracker source instance, world
  frame epoch, and monotonic clock epoch.
- Every untrusted `GateObservationBatch` is stamped at acquisition with its
  target tracker source, world frame, clock epoch, and snapshot time. The
  manager validates an exact stream match before changing state.
- A successful update returns a privately constructed `GateTrackSnapshot`
  containing a deep copy of the tracks and the complete stream stamp plus a
  strictly increasing batch revision. There is no public constructor that can
  wrap arbitrary tracks in trusted provenance.
- Snapshot moves explicitly invalidate the source. Consumers must check
  `valid()` before inspecting a snapshot.
- A numeric clock regression latches the current clock epoch as compromised.
  Later values in that epoch remain rejected even if they numerically overtake
  the previous time. Recovery requires a strictly greater clock epoch.
- Clock-epoch reset clears live tracks and time state but does not reuse track
  IDs or batch revisions within the same tracker source instance.
- Updates run against a deep working copy and commit by no-throw swaps only
  after the output snapshot has also been allocated. Except for the explicit
  clock-compromised latch, a rejected update leaves tracks, identities, times,
  and revisions unchanged.
- Configured defaults bound each observation batch to 64 entries and live
  tracks to 32. Implementation hard caps are 256 and 128 respectively; the
  per-track stability history remains capped at 64 samples.
- The manager's raw vector accessor is named
  `unsafe_tracks_for_diagnostics()` and is not planning authority. The ordered
  selector must consume only sealed snapshots.

## Namespace authority

This in-process manager can prove only that identifiers are nonzero and are
not reused inside its own lifetime. A separate boot-persistent authority must
allocate tracker source instances and world-frame epochs without reuse across
process restarts. Collection code must stamp the batch when measurements are
captured; a receiver must never replace an old batch stamp with the currently
active epoch at delivery time.

## Consequences

- Replayed or in-flight batches from an old source, frame, or clock epoch fail
  before they can consume a revision or modify a track.
- Snapshot batch revisions and track geometry revisions identify exact input
  content, but they are not themselves logical target generations. The ordered
  selector may retain one logical target across safe refreshes while binding
  every issued intent to the exact snapshot it used.
- This layer proves provenance, boundedness, and transactional publication. It
  does not infer course order, prove passage clearance, authorize a crossing,
  or authorize vehicle motion.
