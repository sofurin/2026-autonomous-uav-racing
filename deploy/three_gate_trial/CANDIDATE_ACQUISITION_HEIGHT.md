# Candidate approach acquisition height — 2026-09-08

The 22:32 flight analysis found a roughly 15 cm altitude offset in the candidate stopping target: multiplying the full pitched gate normal by the 0.9 m standoff displaced the target vertically. Complete second-gate rectangles were absent during the candidate approach; recorded images showed the upper bar outside the image. Correcting altitude addresses one contributing planning error, but does not certify camera visibility or repair all perception failures.

## Change

- Intersect the candidate standoff plane with the observed gate-center height. When the 1.2 m endpoint displacement budget is active, allocate it to vertical correction before horizontal advance.
- Use eight knot subdivisions for the candidate approach, tightening the continuous control-hull certificate without changing its curve or limits. Other callers retain four subdivisions.
- Keep an already flowing baseline. Otherwise, for height differences over 0.15 m, try at most 54 two-piece timing variants, with duration at most 1.3 times the baseline. The 0.10 m height band and 0.20 m/s forward speed are soft ranking heuristics, not a camera model or crossing authorization.
- Preserve original start PVA, zero terminal velocity/acceleration, nonnegative forward velocity control points, first-gate clearance >= 0.25 m, candidate standoff >= 0.9 m and all original dynamic certificates. A timing search failure retains the certified baseline.
- Crossing still requires fresh perception and a separately certified trajectory. No new observation means stopping before the candidate, then the existing search behavior.

## Evidence

282 unit tests across 8 executables pass. The recorded 20:49 geometry fixture now ends at the observed gate height. Under an explicitly synthetic visibility assumption (height error <= 0.10 m), after 0.40 s confirmation plus 0/20/40 ms delivery delay, the real crossing builder accepts all three PVA-continuous joins before the approach stops. Minimum crossing forward speeds are 0.157/0.146/0.136 m/s. Old cue timestamps are rejected as stale. Additional tests cover both normal-pitch signs, yaw rotation, both altitude directions and bounded displacement.

Four isolated localhost ROS scenarios pass with an ideal reference follower. Topics are remapped, domain 199 is required, and no automatic arm command is allowed:

| Scenario | First-clear to second-plane | Minimum forward speed to plane | Result |
| --- | ---: | ---: | --- |
| Pitched cue, strict synthetic height band, 0.4 s confirmation | 4.290 s | 0.119 m/s | Continuous handoff, no intermediate search |
| Ordinary candidate reacquisition | 3.415 s | 0.289 m/s | Continuous handoff |
| No new observation | — | — | Stops before second gate, then search |
| Fully confirmed remembered handoff | — | — | 0.052 s handoff, minimum total speed 0.617 m/s |

Negative control using the HEAD/885b95e approach implementation failed the strict-height scenario with search timeout. An intermediate endpoint-only fix completed it in 4.281 s but had a 0.025 m/s forward-speed valley. Timing variants produced 0.111–0.119 m/s across the observed runs, with roughly unchanged total time (4.290–4.345 s). This supports reduced braking in this synthetic scenario, not a demonstrated race-time reduction.

A separate local 144-case geometry/PVA probe included 12 complete timing-search fallbacks and 84 already-flowing baselines. The largest measured build time was 16.58 ms, including a complete fallback search. This is a local measurement, not a worst-case bound or an NUC measurement.

Artifacts: `analysis_outputs/candidate_height_20260908/`. Reproduce integration with `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=199 RACING_HANDOFF_CANDIDATE_APPROACH=1 RACING_HANDOFF_STRICT_HEIGHT=1 python3 ros2_ws/src/racing_px4_control/test/verify_remembered_handoff_ros.py` after sourcing the existing local ROS/build environment.

## Limits and deployment

No aircraft deployment or flight was performed in this optimization turn. NUC still has the previous 885b95e deployment. Real-camera reacquisition, NUC build latency and real flight continuity remain to be measured. This change does not raise speed/acceleration limits, add partial-frame crossing admission, or extend multi-gate preview to the third gate.
