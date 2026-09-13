# Rolling observation continuity

The detector limiter maintains a steady cadence with a bounded 20% early-arrival tolerance. It preserves source frame indices and the configured long-run processing rate.

The unified store can retain independently complete future observations for at most 0.5 seconds, using both original ROS source time and steady time. It never adds confirmation samples or updates timestamps while a future gate is absent. Current-gate loss does not erase fresh future evidence; ambiguity and invalid input invalidate support. A sequential mission crossing preserves forward track identities, while restart and nonsequential epochs reset them.

`course_shapes` configures the ordered course. Its default is empty, preserving single-gate output when the course is unknown; configure [rectangle, rectangle, circle] for the current three-gate task. The configured sequence constrains the current gate even when the live expected-shape topic is unknown. The prefix stops at a shape mismatch; this does not infer unknown same-shape gates. Association allows forward offsets within a 45-degree cone rather than the old fixed 0.3 m axis limit. Gate normals must remain within 0.2 rad; large-turn joint trajectories remain unsupported. Whole-curve execution still checks dynamics and aperture clearance.

Each UnifiedPassageTrack transports its original `observation_header`. Only future independently complete gates may predate the candidate header. The consumer transforms each at its own source time and applies its existing observation-age and geometry-horizon checks. Rebuild racing_interfaces and all dependent nodes together.

Local regression coverage includes jittered 30 Hz input, overspeed limiting, original-time expiry during polling, course shape ordering, sequential identity retention, different-height whole-curve execution, and ROS synthetic rolling historical-future / invalid-future-time cases. Real replay results are recorded separately; synthetic following is not flight validation.
