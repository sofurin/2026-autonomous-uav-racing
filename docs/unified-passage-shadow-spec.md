# Unified passage shadow: implementation and acceptance

User authorization: continue until full/partial identity, history and the shadow
planning entry are unified and offline validation is complete. Existing no-flight,
no-hardware-deployment and no dimensional perturbation campaign boundaries apply.

## Objective

One event ingress, one obstacle store and one conditional MINCO entry accept full
rectangles, full circles and partial rectangular regions. Full/partial transitions
update the same obstacle ID and confirmation history. Both products from one depth
image count once. Multiple currently observed confirmed gates may extend a local
ordered prefix; missing/ambiguous order truncates it. No unseen gate is invented.

Numerical candidates remain explicitly conditional and uncertified. Missing
orientation bounds and the existing failing world-error erosion remain visible;
unification must not claim these physical/calibration questions are solved.

## Design / implementation order

1. A bounded store consumes source-ordered per-image observations, validates
   nominal identity and maintains independent IDs per physical candidate. One
   active ID is latched within the mission epoch. Same-frame evidence is merged
   before updating support; full/partial transitions do not reset support.
2. Pure boundary conversion makes the common region directly from validated
   partial assessment or sealed full observation. No partial-only confirmer is
   called by the unified path. Source dimensions, footprint and errors survive.
3. One numerical request builder accepts a current confirmed prefix and the
   exact event-time VIO head, uses the existing MINCO backend and emits explicit
   source/track IDs, targets, error state and uncertified trajectory samples.
4. A standalone optional ROS executable owns one full/partial join queue and one
   VIO parser. It replaces the two legacy shadow planners in the unified replay
   launch. Existing detector algorithms and old-controller public topics remain
   compatible; the hardware launch defaults are not changed.
5. Synthetic actual-node tests plus recorded replay verify identity transitions,
   source deduplication, prefix growth, withdrawal and source geometry. Record
   current-frame coverage, transition gaps and remaining uncertainty blockers.

## Contracts

- At most 32 joined events and 8 live obstacle records. Source tokens/indices
  advance; duplicates, mismatched stamps, overflow and malformed input clear
  current output. Mission reset never reuses a previous target identity.
- Full and partial messages for the same image share one event-time transform.
  A missing counterpart cannot act as a negative observation or silently bypass
  the join. Input/VIO waiting has a 0.5 s source and steady deadline.
- Confirmation: three distinct image events spanning at least 0.15 s, maximum
  supported gap 0.3 s, source/steady freshness at most 0.5 s. Association uses
  fixed anchors (0.3 m and 0.2 rad), preserving signed normals and equivalent
  rectangle in-plane axes. Low-quality full evidence cannot create support.
- No nearest-order choice resolves overlapping identity hypotheses. Nearby
  conflicting shapes or non-unique assignments withdraw output. The active
  target never switches to a different ID merely because it vanished.
- Current planning uses current-frame observations. Retained history can help
  reconfirmation but cannot republish missing geometry. Future prefix gates must
  be confirmed and ordered with explicit spacing and lateral constraints.
- Full/partial metadata and uncertainty coverage remain distinct evidence fields
  in the same record. No unconditional handoff or reduced error bounds.
- Candidates are shadow_only/candidate_only, path_clearance_checked=false and
  crossing_authorized=false; no PX4 publisher exists.

## Source layout / commands

Common store/conversion/planner live under `racing_planning_ros/include` and `src`;
GTests under `test`, ROS contracts in `racing_interfaces/msg`, replay/runtime
checks under `tools`. C++17, Eigen and existing ROS Humble/MINCO dependencies only.

Example style: `if (!event.valid()) return rejected;` — bounded pure helpers,
explicit status/result types, no exceptions across sealed conversion boundaries.

Build in WSL, using the isolated install/build trees:

```bash
source /tmp/passage-minco-install/setup.bash
cmake --build /tmp/passage-minco-build/racing_planning_ros -j2
ctest --test-dir /tmp/passage-minco-build/racing_planning_ros --output-on-failure
```

Interface changes first build/install `racing_interfaces` in the same isolated
workspace. Runtime verification uses localhost-only ROS domains with no vehicle.

## Success criteria / boundaries

- [x] Partial → full → partial keeps ID, support and candidate availability when
  each current observation meets the same stated conditional admission rules.
- [x] Same source image on two streams never supplies two confirmations.
- [x] 1 → 2 → 3 observed-gate prefix uses one MINCO builder; ambiguity/missing
  geometry truncates or withdraws the prefix without substituting another ID.
- [x] Late VIO, duplicates, absences, expiry, reset, shape conflicts and next-gate
  observations cannot revive old output or inherit an unrelated identity.
- [x] Actual-node integration and exact-source recorded replay pass; old detector
  outputs are unchanged; measurements and unresolved constraints are documented.

Accepted offline results and limitations are recorded in
`docs/flight-baselines/unified-passage-shadow-2026-09-06.md`. The recording contains
only one-gate eligible prefixes; the one/two/three-gate behavior is verified with
synthetic actual-node fixtures. The remaining low-quality hold and physical error
bounds are not declared solved by this architectural unification.

Always test each increment and inspect the diff before committing. Continue the
already authorized offline work without intermediate approval gates. Do not
deploy, arm, fly, invent measured dimensions or silently certify unknown bounds.
