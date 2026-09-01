# Flight-bag audit and replay gate

Use `scripts/flight_bag_audit.py` before drawing detector, selector, planner, or
pilot-mode conclusions from a retained flight. The command is deliberately
offline: it reads rosbag2 metadata, hashes storage bytes, reads the adjacent
session sidecar when present, and writes JSON to standard output. It does not
import ROS, open the sqlite/MCAP storage as a database, deserialize messages, or
change any input file.

```bash
python3 scripts/flight_bag_audit.py \
  /path/to/gate_alignment_YYYYMMDD_HHMMSS_microseconds \
  --profile legacy-flight
```

The optional `--session-manifest /path/to/session.json` overrides automatic
discovery of `<bag-name>.session.json` next to the bag directory. JSON keys,
topic lists, problem lists, and traceability fields are sorted so repeated runs
over the same paths and bytes are byte-stable.

Exit codes are:

- `0`: structurally valid, satisfies the selected evidence profile, and has
  complete clean-source traceability;
- `1`: readable, but profile evidence or reproducibility evidence is missing;
- `2`: structurally invalid or a declared metadata/storage integrity check
  failed.

## Profiles

`legacy-flight` is the minimum causal-evidence profile for the current
single-target flight controller. It requires non-empty, correctly typed VIO,
PX4 state/failsafe/command, trajectory command, single-target guidance, mission
state/count, depth image/camera-info, and IMU topics. It also requires both:

- `/fmu/out/manual_control_setpoint`;
- `/fmu/out/vehicle_control_mode`.

Vehicle status alone is not RC/manual-control evidence and cannot identify
whether a pilot input, RC loss, command acknowledgement, failsafe, or mission
logic caused a mode transition.

`shadow-planner` is the retained profile name, but its current contract reaches
only the selector boundary. It includes every `legacy-flight` requirement and
additionally
requires:

- `/perception/gates/detections` with type
  `racing_interfaces/msg/GateDetectionArray`;
- `/planning/shadow/selection` with type
  `racing_interfaces/msg/PlannerShadowSelection`;
- non-empty `/tf` and `/tf_static`, both with type
  `tf2_msgs/msg/TFMessage`.

The prefix is intentionally non-authoritative: shadow topics must not be wired
to `/fmu/in/*`. An arbitrary heartbeat under that prefix does not satisfy the
profile. The audit still lists every shadow topic, but does not invent a
message-level planner success judgment from metadata alone. The TF evidence
retains frame relationships for replay; the later adapter must still verify a
complete, time-aligned sensor-to-world chain and calibration uncertainty.
Because the current typed message contains selection status rather than a
trajectory result, solve outcome, or duration, `suitable=true` for this profile
does not prove that a path optimizer ran and cannot support solve-time claims.

Both profiles report every metadata topic with its type, message count, and
whole-bag average rate. They do not impose unmeasured rate thresholds. A rate is
an inventory signal; burst timing, latency, dropouts, target stability, and
mission transitions require a later message-level replay analyzer.

## Hashes and traceability

The report includes:

- raw `metadata.yaml` SHA-256;
- SHA-256 and byte count for each top-level rosbag storage file;
- `bag.sha256`, a canonical SHA-256 over the metadata hash plus the ordered
  storage-file names, sizes, and hashes;
- raw session-sidecar SHA-256;
- checks of the session-declared metadata hash, storage names/sizes, and
  configured `recorded_topics` coverage;
- the recorder's `bag_valid`, `bag_reindexed`, and `forced_termination`
  outcome. An explicit `bag_valid=false` is an integrity failure even when the
  remaining metadata is readable; a later repair must produce separate,
  retained repair evidence rather than silently overriding the failed session;
- `recorder_exit_code` and `terminal_state`. A forced termination or nonzero
  recorder exit may leave a structurally readable partial bag, so `valid` may
  remain true but the causal-evidence profile becomes `suitable=false`.

The recorder's current schema-v2 sidecar provides these fields, which the audit
recognizes directly:

- `source_git.repository_root`;
- `source_git.commit`;
- `source_git.dirty`;
- `source_git.status_sha256`;
- `recorded_topics`.

Older flat `repository_commit`/`repository_dirty` fields remain accepted as a
compatibility fallback. They are not the preferred schema.

Schema v2 does not yet provide all information needed for reproducible A/B
replay. The audit therefore keeps `reproducible=false` until the sidecar also
contains:

- `runtime_image`;
- `build_receipt_sha256`, matching a retained adjacent
  `<bag-name>.build.json` receipt for the binaries and overlays actually built;
- `launch_file` and `launch_arguments`;
- `parameter_files_sha256`;
- `calibration_sha256`;
- `vehicle_id`;
- `course_profile`.

A present but dirty source tree is also not called reproducible: a status hash
identifies the dirty state but cannot reconstruct the uncommitted patch. The
session's recorded container path may differ from a host-mounted or copied bag
path. `output_path_matches` reports that fact, but relocation is not treated as
bag corruption. Commit IDs, SHA-256 values, immutable container digests, file
hash maps, string identifiers, schema version, and clean/status consistency are
validated rather than accepted merely because they are non-empty. Unknown
session schema versions remain usable for topic inventory but cannot receive a
reproducibility pass.

The build receipt requirement is deliberate. With `--symlink-install`, Python
may resolve to the current source checkout while an older C++ binary remains in
the install tree. A source commit alone therefore does not identify executed
software. The build command still needs to generate a schema-validated receipt
that inventories the executed overlay and binaries, and the bag recorder still
needs to retain it. Until that generator and schema land together, the auditor
fails closed with `build_receipt_schema_unsupported`: even an adjacent receipt
whose bytes match `build_receipt_sha256` cannot make a bag reproducible.

## Current retained-flight baseline

The latest known real-flight artifact is:

```text
/home/zjutdeus/docker_ws/flight_data/rosbags/2026-08-31/
  gate_alignment_20260831_130722_207882
```

The previously reviewed flight timeline was takeoff, first `GateCross` at about
19.7 s, second-gate search hold at about 27.4 s, and timeout abort at about
51.5 s. Those timestamps came from the prior flight review, not this metadata
auditor. The bag predates candidate-batch recording and contains only the legacy
single-target perception evidence; it has no
`/perception/gates/detections`. It also lacks the newly added RC/control-mode
recorder evidence. Consequently it can support legacy state/rate inventory, but
cannot by itself compare a multi-candidate selector, prove why control mode
changed, or validate a shadow planner.

## Experiment matrix

| Stage | Artifact/run | Required evidence | Decision enabled |
| --- | --- | --- | --- |
| 0 | Audit the 2026-08-31 retained bag with `legacy-flight` | Stable hashes, core topic rates, explicit missing RC/candidate/shadow evidence | Establish exactly what the flight can and cannot answer; no parameter tuning yet |
| 1 | Fixed-version offline detector replay of retained compressed depth | Original bag hash, replay commit/image/config/calibration hashes, derived `/perception/gates/detections` | Measure candidate availability and detector cost without flight-control authority |
| 2 | Fixed-version selector shadow replay | Candidate batches, typed `/planning/shadow/selection`, TF evidence, and retained build/config/calibration hashes | Compare `NeedMoreEvidence`, ambiguity, and current-target stability while commands remain disconnected; no optimizer claim |
| 2b | Future optimizer shadow replay | A separately versioned planner-result topic with input provenance, outcome, trajectory identity, budget, and solve duration | Compare feasibility and solve time only after that message and implementation exist |
| 3 | Randomized six-gate SITL | Same recorder profile, candidate and shadow topics, deterministic course seed/profile | Tune evidence windows and speed only after causes of holds are observable |
| 4 | New recorder smoke flight, hover/search only | Schema-v2 source fields, both RC/control-mode topics, future config/calibration fields | Verify recorder and abort attribution before crossing |
| 5 | One-gate, then three-gate, then six-gate real flights | One change per run; retained bag/session hashes and the same message-level metrics | Increase speed only when failures can be assigned to perception, ordering, planning, control, or operator input |

The immediate missing implementation after this audit gate is a deterministic
message-level replay analyzer. It should compute state dwell times, guidance and
candidate valid duty cycles, target-ID/geometry stability, selector rejection
reasons and hypothesis-budget outcomes, commanded versus achieved speed, and
explicit hold/abort causes. Planner feasibility and solve duration remain a
Stage 2b metric after a typed planner-result topic exists. Metadata rates alone
cannot quantify “too conservative.”
