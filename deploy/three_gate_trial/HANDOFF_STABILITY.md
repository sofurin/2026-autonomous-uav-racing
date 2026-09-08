# First-to-second gate handoff: 2026-09-08 20:27 / 20:30

Both recordings used `f29237b`, with the detector topic wiring corrected.

| Measurement | 20:27:03 | 20:30:32 |
| --- | ---: | ---: |
| First-gate crossing duration | 3.438 s | 3.239 s |
| First clearance to second crossing start | 0.060 s | 4.961 s |
| Remembered handoff started | Yes | No |
| First-gate mean horizontal speed | 0.470 m/s | 0.480 m/s |
| First-gate peak tracking error | 0.0991 m | 0.0911 m |
| Second-gate mean horizontal speed | 0.526 m/s | 0.446 m/s |

20:30 completed its stopping tail in 1.780 s, searched for 2.980 s, and aligned
for 0.202 s. Its first-gate execution clock remained at full speed. No
remembered-handoff preparation/rejection event was emitted. This was not an
attempted handoff that the optimizer or tracking check rejected.

## Observation timing

Using recorded receipt order, source-time local pose interpolation and the
deployed 0.031627 s camera offset, four eligible observations of gate two
occurred at source times:

```
1788870691.1936283
1788870691.2936814
1788870691.3603835
1788870691.3937345
```

They span 0.2001062 s. Their centers differ by less than 0.08 m and their
normals by less than 0.10 rad. The last arrived 0.240745 s before first-gate
completion. The original tracker required four observations spanning 0.4 s,
so it could not confirm this short but consistent view.

The candidate adds a fast confirmation branch: at least four distinct source
times spanning at least 0.2 s, with every pair of centers within 0.08 m and
normals within 0.10 rad. The original 0.4 s branch and its 0.15 m / 0.20 rad
consistency bounds remain for noisier observations. Full-frame, shape,
quality, age, ambiguity, epoch and localization requirements are unchanged.
No single-frame permission or physical opening certificate is introduced.

This changes the remembered tracker only. Gate acquisition elsewhere still
uses its existing evidence window. Speed, acceleration, tracking allowance,
manual arming, planner seam checks and VIO limits are unchanged.

## What the tests establish

- The short recorded geometry regression failed before the fix and passed
  after it. Shorter spans, duplicate timestamps, partial gates, and larger
  center/normal disagreement do not qualify for the fast branch.
- Noisier observations still confirm through the original longer window.
- All 262 C++ tests pass, including previous stale/ambiguous/reset and
  handoff fallback tests.
- An isolated localhost ROS test with only four synthetic observations over
  0.209 s, followed by visual dropout, completed two gates. Clear-to-handoff
  was 0.0521 s; minimum reference speed around the seam was 0.6167 m/s.
- Both recent recorded observation sequences now confirm before first
  completion. The geometry preview is feasible for both. This is not a full
  replay of a changed vehicle response and does not establish real-flight
  success for the candidate.

Evidence is under `analysis_outputs/handoff_stability_20260908/`, including
input topic extracts, the reproducible analysis, raw/deferred observation
audits, short-view ROS outputs and CTest results.

## Remaining optimization opportunities

The successful 20:27 seam maintained position/velocity continuity: adjacent
commands changed by at most 0.0123 m / 0.0070 m/s in the inspected window,
and tracking error stayed below 0.0433 m. The next frame changed commanded
acceleration by 0.234 m/s², mainly in the bounded feedback correction. A
future feedback-jerk treatment may smooth this; it is not fixed by this change.

Some images arrive before the newer local-position sample required to
interpolate their source pose. A counterfactual 40 ms wait recovers one more
eligible second-gate frame in each recording. In 20:30 that still spans only
about 0.267 s, so buffering alone does not satisfy the old 0.4 s condition.
A bounded delayed-observation queue would require its own expiry/reset tests
and is not implemented here.

These comparisons exclude the later operator Offboard exit and subsequent
VIO fault as explanations for the earlier first-to-second handoff difference.
