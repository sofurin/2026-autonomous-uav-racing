# NUC live baseline — 2026-08-14

This directory records the immutable inventory of the live NUC workspace at
`/home/zjutdeus/docker_ws/uav`. It is the migration authority for the unified
repository. The pre-existing local checkout is not a source of flight truth.

## Integrity

- Transport archive reported by the capture process:
  `9c2c47bcc24793ade411ecbc6e9cc29a3c1fcdfb4c94e3ac76e97a1d20267747`
  (`458301440` bytes).
- Complete extracted snapshot: `1066` regular files. This includes the tracked
  root recovery files and the pre-success-detector backup found by the final
  remote inventory.
- `metadata/source-files.sha256` SHA-256:
  `f15cdc2e1ada716dacdb75b5f50ae2641b60e31acea784c4dd5380418b8c4f3e`.
- `metadata/source-files.stat.tsv` SHA-256:
  `b2ecdd0bee86e5d189d26e029a53ce60f82d203bcd9e7f87dfd824260ba572d3`.
  Its columns are path, mode, size, and modification time.
- `metadata/remote-file-modes.tsv` SHA-256:
  `c17aade3624c619de2e1879b5b875dc6f3104d71e151c2e5c4c518cadd6f9624`.
- Complete local recovery archive SHA-256:
  `9d7b5bc738303dc895fa7ee1b944e03c715af97ae00139985b8069f859f6bedb`
  (`171280676` bytes).

The recovery archive is intentionally outside Git at:

```text
/home/lenovo/uav/nuc-baseline-archives/20260814/nuc-live-20260814-source-complete.tar.gz
```

That path is a recovery location, not a deployment input. Copy the archive to
managed team storage before removing this machine or this WSL distribution.
The sibling `source-initial-1057.tar.gz` is retained only as a superseded
recovery artifact and must not be selected for migration.

Verify an extracted copy with:

```bash
python3 scripts/verify_nuc_baseline.py \
  --root /path/to/extracted/source \
  --manifest nuc_baseline/20260814/metadata/source-files.sha256
```

Verify the protected active-flight subset in the current root layout with:

```bash
python3 scripts/verify_nuc_baseline.py --root . \
  --manifest nuc_baseline/20260814/metadata/flight-baseline.sha256 \
  --allow-unexpected
```

`flight-baseline.sha256` covers the effective D435/OpenVINS, DDS, bridge,
launch, hover, landing, and safety-gate files. New competition modules may be
added without changing it. Any proposed change to a listed file requires an
explicit flight-baseline review and cannot be merged as incidental refactoring.
Both the effective nested OpenVINS configuration (`21 Hz`) and the differing
tracked root provenance copy (`31 Hz`) are protected; runtime symlink evidence
is recorded in `metadata/effective-runtime-paths.txt`.

`flight-baseline-import.sha256` and `.paths` preserve the original imported
`ros2_ws/src` path mapping as immutable historical evidence. The active
manifest keeps the same 28 paths with the six NUC packages mapped to root
`src/`. Twenty-six hashes remain identical. The hardware and offboard launch
hashes follow the later NUC-authoritative commit `7c34f77d0f0d14696131904c5992d19d461bd13b`
(`修改start`) from `dofarifa/Unmanned-Aerial-Vehicle`, which restores the proven
configurable `auto_start` path with a default of `true` while retaining manual
arming. `legacy-baseline.sha256` remains evidence for the archived donor;
verify it only against the pre-refactor tag or an extracted recovery archive.
The external donor archive is recorded in `metadata/donor-archive.sha256` and
the same tree remains available from tag `archive/racing-donor-20260814`.

## Migration guardrails

- Do not edit the captured `source/` tree.
- Do not run `git clean`, `git reset --hard`, or `git submodule update` in the
  live NUC workspace.
- Do not copy `build/`, `install/`, `log/`, bags, device data, or caches into
  the product repository.
- Import team-owned packages and flight configuration byte-for-byte first.
- Keep the flight baseline non-default until clean-build, prop-off, tethered,
  and real-flight acceptance gates have passed.
- Treat OpenVINS datasets as upstream test data. They remain in the recovery
  archive and are not copied into GitHub.

The baseline is evidence of the code that existed on the NUC. It is not evidence
that every captured executable or mission profile completed a safe flight.
