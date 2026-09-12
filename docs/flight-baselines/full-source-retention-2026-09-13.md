# Preserve complete gate evidence through a same-image partial merge

The unified producer previously emitted only the intersection expressed in the
partial assessment's plane. This correctly retained its narrower nominal region,
but discarded the complete detector's modeled opening, plane and known normal
error. Both were needed to distinguish missing evidence from an overly narrow
combined result.

This change retains the original complete source separately in
UnifiedPassageTrack.full_source, through merging, the per-track store and ROS
publication. The existing combined geometry and flight admission remain intact.

## Contract

FullPassageSource version 1 contains one complete, quality-accepted detector
observation from the parent's exact image time and world frame. It carries:

- the full producer's original sequence, independently of the partial sequence;
- its own plane, crossing target, nominal region and modeled opening;
- its shape, model key, embedded budget, quality and uncertainty fields.

Version 0 is the entirely default message and supplies no evidence. A version 1
opening remains a dimension-model assumption; it is not a measured inner opening.
Negative in-plane error remains unknown.

The enclosing track still describes the combined region. For a full/partial
merge its source_mask remains 3, its narrower polygon remains on the partial
plane, and its angular unknowns remain explicit. Its direct
opening_region_version remains 0: a consumer cannot accidentally expand the
combined region by treating it as an un-eroded opening.

Full-only records must agree exactly with their full source. Merged records must
be contained in the full source's nominal polygon after projection along the
combined plane's crossing lines. This is nominal consistency, not an additional
physical error certificate. Source validation runs before store admission and
publication, checking timestamps, frames, shape, model/budget agreement, complete
source availability, valid convex/coplanar geometry, and target containment.

Same-image fusion still counts as one observation. A later partial-only image
does not inherit or re-date this record. Cross-frame complete-reference memory
requires a separate source-age/error-update contract and is not implemented by
version 1.

## Verification

- The original implementation failed the new preservation checks; complete and
  partial planes offset by 4 cm now retain their respective coordinates.
- 26 relevant C++ producer tests pass. The negative-case test exercises 17
  timestamp/frame/model/shape/budget/geometry/availability faults through both
  store admission and the candidate publisher.
- The real unified ROS node passes the existing transition/identity/expiry
  scenarios plus source preservation and no stale re-timestamping. It uses a
  recorded partial region as a fixture with synthetic full detections, VIO and
  timing. This is not a replay demonstrating improved flight performance.
- The control package builds against the matching generated message interface;
  all 388 C++ regression tests pass.
- Its isolated body-envelope ROS fixture completes three synthetic gates and
  emits no automatic arming command. This checks interface compatibility and
  existing behavior, not execution of the new full-source field.

Artifacts:

- /tmp/full-source-final-tests.log
- /tmp/full-source-runtime-final.log
- /tmp/full-source-runtime/summary.json
- /tmp/full-source-control.log
- /tmp/full-source-control-ros/ros_validation.json

The two changed message definitions are identical in the producer and control
integration worktrees and registered in both builds. Their pre-existing package
differences remain; in particular, the producer has the newer boundary diagnostic.
ROS generated layouts changed: rebuild both sides together before any deployment.
No NUC files, live launches, flight parameters or flight state changed.

## Remaining work

The flight executor does not yet read full_source; it continues using the
combined region. Do not claim this change alone reduces waiting or makes a gate
admissible.

Next, use the preserved source to implement and test joint constraints and
cross-frame updates without throwing away partial evidence or re-dating an old
observation. Independently, obtain supported inner-edge geometry and a reviewed
rectangle orientation-error model. These are still required for the planned
continuous aperture traversal; this patch supplies the missing source data.
