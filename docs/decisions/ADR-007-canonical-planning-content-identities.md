# ADR-007: Bind planning proof content with canonical strong identities

## Status

Accepted for local planning and proof composition. A content identifier is not
an execution authorization.

## Date

2026-09-01

## Context

The immutable global spline, its continuous-range witness, and admitted
turnaround evidence already own deep copies of the values they certify. That
prevents a caller from mutating one in-process object behind an existing proof.
The next ordered-passage, braking, turn-space, serialization, and adoption
layers must also prevent a trajectory, witness, or evidence snapshot from being
mistakenly combined with a proof for different content.

Existing producer IDs, revisions, frame epochs, timestamps, and locked-passage
IDs establish provenance relationships. They do not identify every numerical
field in a trajectory or admitted evidence snapshot. C++ object memory is not a
portable encoding because it includes implementation-dependent layout,
padding, `size_t`, endianness, and potentially indeterminate bytes.

## Decision

Introduce four non-default-constructible, non-interconvertible SHA-256 identity
types:

- `GlobalTrajectoryContentId`;
- `GlobalSplineContinuousWitnessContentId`;
- `BaseEvidenceSnapshotContentId`;
- `DirectionalEvidenceSnapshotContentId`.

Each type owns exactly 32 bytes and exposes lowercase hexadecimal rendering.
Only the corresponding canonical computation function can construct it.
Equality is available only between values of the same strong type. The
wrappers are deliberately non-trivially-copyable so a C++20 consumer cannot
use `std::bit_cast` to relabel one content domain as another.

The implementation follows the SHA-256 algorithm and message-padding contract
specified by NIST FIPS 180-4. The hasher is private to the library and fails
closed for an unrepresentable bit length, invalid byte input, an update after
completion, or repeated completion.

### Canonical binary encoding

Every object schema starts with fixed project magic, an object-specific domain,
and an explicit schema version. The encoding is deliberately independent of
C++ object representation and transport serialization:

- unsigned integers and all sequence counts are fixed-width `uint64` in
  big-endian byte order;
- byte strings have an explicit `uint64` length followed by their exact bytes;
- binary64 values are encoded from their raw IEEE 754 bits in big-endian byte
  order;
- vectors, nested vectors, knots, stamps, and evidence structures use a fixed,
  documented field order with an explicit count at every variable-length
  boundary;
- no struct memory, padding, `size_t`, locale-dependent text, decimal float,
  DDS/CDR payload, or implementation-defined hash enters the digest.

NaN and positive or negative infinity are rejected. The sign bit of zero is
preserved, so `+0.0` and `-0.0` identify different content. This layer defines
exact content identity, not approximate mathematical equivalence. IEC 60559
platforms whose binary64 memory word order does not match `uint64` fail closed
through a fixed `1.0` raw-bit sentinel; they do not emit a platform-specific
permutation of the canonical bytes.

### Covered content

The trajectory identity covers the representation profile, every break time,
all original translation/yaw control values, all stored derivative control
values, and both realized endpoint knots. The fixed knot vectors are a
deterministic consequence of the encoded breaks and named representation
profile; they are not a second independently supplied authority.

The continuous-witness identity covers the trajectory identity, required start
and terminal knots, the complete ordered corridor union, every assigned
corridor index, all requirements, all work limits, all certified bounds, and
the certifier profile.

The base-evidence snapshot identity covers every raw field and every admitted
binding field in `AdmittedBaseTurnaroundEvidence`. The directional snapshot
identity covers the complete base snapshot, complete next-leg evidence, and
both base and next-leg bindings. Changing only a next-leg preview therefore
leaves the base identity unchanged and changes the directional identity.

### Authority boundary

These digests detect accidental content substitution when later proof products
compose exact snapshots. SHA-256 content equality does not authenticate the
producer, prove collision impossibility, validate freshness or geometry, grant
a lease, capture revocation state, or authorize motion. A future atomic
adoption product must separately bind the validator configuration/profile,
current authoritative context, execution-and-guard time window, controller
compatibility, and revocation generations.

## Consequences

- Ordered-passage, braking, turn-space, and adoption proofs can refer to strong
  content types instead of loose IDs or caller assertions.
- Any schema or profile change intentionally changes the digest namespace and
  requires new golden vectors and migration logic.
- Exact bit identity is intentionally stricter than numerical equality; a
  producer that wants zero normalization must do so before constructing the
  certified object and must name that behavior in its profile.
- Canonical encoding adds bounded linear work over already capped trajectory,
  corridor, and evidence sizes. It neither invokes MINCO nor changes the
  executed trajectory representation.
- Replay, resource measurement, SITL, NUC integration, and real-flight
  validation remain later gates.
