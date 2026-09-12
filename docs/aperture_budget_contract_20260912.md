# Per-track aperture budget integration (2026-09-12)

Independent aperture planning now credits explicitly declared embedded tracking allowance once. For a total execution requirement of 0.16 m and an embedded 0.02 m, it erodes the nominal polygon by an additional 0.14 m, plus the existing full center/angular error terms. Surplus embedded tracking never expands the polygon. Body and safety profiles are carried for provenance; this does not verify either the physical opening or the airframe envelope.

## Contract and source ownership

`NominalApertureBudget.msg` version 1 names assumed projected body width/height, per-boundary isotropic tracking allowance and safety margin, in metres. It is attached to each `UnifiedPassageTrack`, not reconstructed from the enclosing current assessment or parsed from an opaque model key. Production full, partial, circle and merged observations obtain their ledger from the validated source assessment. Track storage preserves it and treats changed budgets as incompatible identity evidence. Serialization copies each track's own ledger, including future gates.

The independent controller requires version 1, positive finite body dimensions and finite nonnegative margins. Unknown versions, missing or malformed fields cannot authorize crossing. The producer may retain an all-zero unknown ledger as a shadow diagnostic, never as execution proof. Existing geometry verification, source time, epoch, completeness, nonempty position diagnostic and angular-bound requirements remain. No positional credit is claimed for partially observed or fused polygons: their additional pose/hypothesis erosion still needs separate analysis.

The policy tracking allowance now explicitly means the total execution tracking tolerance for the independent mode; existing controller-aligned execution behavior is unchanged. All gates use the same budget-aware region function, including moving continuation.

Producer source is isolated at `/home/lenovo/uav/worktrees/aperture-budget-producer-20260912`, based on production perception `f52df6f`, commit 886051b1bf60b66411a1de27b26f7909e8eab312. Consumer source is `/home/lenovo/uav/worktrees/ir-preview-integration-20260912`, based on `b5afc88`. The older perception directory in the consumer worktree is not the production source.

## Evidence

- RED tests reproduced duplicate tracking rejection and acceptance of absent/malformed ledgers before the consumer fix. Producer RED tests reproduced dropped ledger fields and missing serialization validation.
- 383 control C++ tests in 14 suites pass; COUNT_886051b1bf60b66411a1de27b26f7909e8eab312 relevant producer C++ tests in 3 suites pass. Both `offboard_mission` and `unified_passage_shadow_node` compile against the newly generated interface. Two existing interface contract suites and four audit Python tests pass.
- The ROS fixture with fixed world gates, 10-degree pitch and contradictory legacy guidance completes rectangle–rectangle–circle. First handoff takes 0.0735 s, minimum handoff speed 0.5909 m/s, maximum position step 0.0132 m. This is an ideal reference follower, not airframe simulation or flight evidence.
- Missing and negative tracking ledgers each complete zero gates and produce `aperture_geometry_or_error_budget_unproven`. Legacy two-gate execution still passes. All outputs are remapped; no arming command is emitted.
- Re-running the old recording's decoded JSON and recorded producer profile gives 151 complete candidate publications. At a total tracking requirement of 0.16 m, removing the duplicated 0.02 m still restores **zero** position regions, even before angular erosion. These old messages have no budget ledger; profile-based inference is confined to this offline diagnostic.

The recorded full rectangular nominal half-height is 0.08 m under the assumed 1.20 x 0.70 m opening / 0.40 x 0.40 m body profile. Even the configured fixed center-error terms alone are 0.08 + 0.02 = 0.10 m, before plane residual and range-dependent transform error. Therefore this contract repair cannot by itself unlock recorded rectangular crossings. Full rectangle in-plane angular bounds also remain unknown. These are model/uncertainty limitations, not measured airframe drift.

## Build and deployment boundary

No NUC deployment, restart or flight was performed. This changes ROS wire layout: rebuild `racing_interfaces`, every publisher/subscriber using `UnifiedPassageTrack`/`UnifiedPassageShadow`, and their enclosing messages together. Do not pair old generated Python/CDR with the new C++ binary or deserialize an old rosbag with the new schema. Rollback must restore the matching interface and node set together. Production perception sources must be combined with consumer control sources, not replaced by the consumer worktree's older perception tree.

The isolated verification build is `/tmp/aperture-budget-build/{interfaces,planning_ros,control}` and the new interface prefix is `/tmp/aperture-budget-install/racing_interfaces`. The exact local build scripts/logs are `/tmp/aperture-budget-{interfaces,producer-green,control}.sh/.log`; ROS scripts/logs use `/tmp/aperture-budget-ros*`. Machine-readable results accompany this document.

Next work is to validate the physical opening/body projection assumptions and derive defensible directional position/angular bounds from source depth and calibration evidence. Do not simply zero unknown angles or relabel a shadow nominal region as verified geometry. This increment is one completed prerequisite for replacing the old route, not completion of the full independent racing controller.
