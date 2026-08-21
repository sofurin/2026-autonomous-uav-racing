# Square-and-circle 4.2 m flight baseline

This is the authoritative regression baseline for the current racing stack.
It supersedes the older `13f7656` legacy single-obstacle flight as the source
for controller and launch parameters.

## Evidence boundary

- Operator-confirmed real flight: one rectangular gate followed by one circular
  gate was crossed successfully, followed by landing.
- Runtime lineage: `20dfa7d` (`feat: fuse square and circle gate runtime`) through
  `50fe84d` (`fix: extend two-gate course boundary`).
- Preserved NUC runtime: `/home/zjutdeus/docker_ws/multi-gate-runtime-20dfa7d`,
  with repository HEAD `50fe84d` when audited on 2026-08-21.
- The original success rosbag is no longer present. This record therefore does
  not claim replay-derived trajectory or timing measurements.

## Parameters that define the proven path

The following `gate_alignment.launch.py` defaults at `50fe84d` are the two-gate
regression contract:

| Parameter | Proven value |
| --- | ---: |
| `takeoff_altitude_m` | `1.5` |
| `phase_timeout_s` | `30.0` |
| `planned_descent_rate_m_s` | `0.15` |
| `land_handoff_height_m` | `0.10` |
| `inter_gate_settle_s` | `0.5` |
| `gate_search_min_altitude_m` | `0.30` |
| `gate_search_timeout_s` | `8.0` |
| `gate_approach_standoff_m` | `1.3` |
| `initial_alignment_guidance_dropout_grace_s` | `1.5` |
| `post_approach_guidance_dropout_grace_s` | `1.0` |
| `max_altitude_m` | `1.9` |
| `max_horizontal_distance_m` | `4.2` |
| `max_alignment_horizontal_step_m` | `0.60` |
| `max_alignment_vertical_step_m` | `0.60` |
| `prediction_error_consecutive_samples` | `3` |
| `max_position_prediction_error_m` | `0.08` |

## Regression rule for multi-gate work

Multi-gate search, obstacle identity, arena bounds, and landing-target support
may be added around this behavior. The two-gate regression must still use the
values above unless a later operator-confirmed flight establishes a replacement
baseline. Software-only tests are supporting evidence, not a replacement for
that flight regression.
