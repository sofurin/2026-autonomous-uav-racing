# ADR-008: Braking path-length evidence contract

- Status: Accepted
- Date: 2026-09-01

## Context

The turnaround evidence schema previously carried actuation delay, brake
build-up, pre-brake acceleration, and guaranteed deceleration as scalar values.
Those names did not state whether the guarantees applied to one coordinate,
the gate normal, commanded acceleration, or actual three-dimensional vehicle
speed. A planner therefore could not soundly turn them into a collision-free
stopping region near a protective net.

## Decision

`MotionSafetyEnvelopeEvidence` now names its braking semantics explicitly with
`GuaranteedBrakingModel`. The only admitted model is
`ScalarSpeedPathLengthBoundV1`:

- during actuation delay and brake build-up, actual center-of-mass speed
  magnitude grows at no more than the declared forward-acceleration bound;
- after full brake authority is established, actual speed magnitude decreases
  at no less than the declared braking-deceleration bound until zero;
- the guarantee is direction-independent and therefore bounds actual path
  length, not displacement along an assumed gate normal.

The two rate bounds hold over every subinterval of their named phases (or
almost everywhere with the corresponding integral inequalities). For trigger
speed upper bound `v0`, delay/build-up upper bound `tau`, acceleration bound
`a`, and braking bound `b`, the checker will outward-round:

```text
v1 = v0 + a * tau
d  = v0 * tau + 0.5 * a * tau^2 + v1^2 / (2 * b)
```

An unspecified or unknown model fails admission. The first ordered stop proof
must use the resulting path-length bound as a spherical reachable set contained
inside one admitted convex free-space corridor. A future tighter directional
or lateral-drift model requires a new enum value and checker; it must not alter
V1 semantics.

The base and directional canonical evidence schemas advance to version 2 and
encode the enum as a big-endian unsigned 64-bit value. Trajectory and continuous
witness schemas remain version 1 because their wire layouts did not change.
The new evidence-v2 golden digests were independently reproduced by a Python
big-endian encoder that first reproduced both prior evidence-v1 goldens.

## Consequences

- Near-net planning can reject a high-speed candidate and accept a separately
  certified lower-speed candidate without assuming the brake direction.
- Producers must establish the end-to-end physical guarantee for the exact
  vehicle, controller, actuator configuration, and operating mode before this
  evidence can be admitted.
- This contract alone is not a stopping witness, execution lease, controller
  compatibility proof, or evidence that a real vehicle has stopped.
