# NUC live baseline — 2026-08-14

This directory records the immutable inventory of the live NUC workspace at
`/home/zjutdeus/docker_ws/uav`. It is the migration authority for the unified
repository. The pre-existing local checkout is not a source of flight truth.

## Integrity

- Transport archive reported by the capture process:
  `9c2c47bcc24793ade411ecbc6e9cc29a3c1fcdfb4c94e3ac76e97a1d20267747`
  (`458301440` bytes).
- Extracted snapshot: `1057` regular files.
- `metadata/source-files.sha256` SHA-256:
  `4abaf2c66d414c8017f704d9d65e19603f164beeb43f141ce9b8bbc298862de8`.
- `metadata/source-files.stat.tsv` SHA-256:
  `668b9e76ed4bcaea1714394d0d615d48e29c00a4f7114d42b3c10b86442afa15`.
- Local recovery archive SHA-256:
  `09770eee37692ed753dbe2374e4755dd2d89c1b857de04a52ac50cb18e17bd87`
  (`171288388` bytes).

The recovery archive is intentionally outside Git at:

```text
/home/lenovo/uav/nuc-baseline-archives/20260814/nuc-live-20260814-source.tar.gz
```

That path is a recovery location, not a deployment input. Copy the archive to
managed team storage before removing this machine or this WSL distribution.

Verify an extracted copy with:

```bash
python3 scripts/verify_nuc_baseline.py \
  --root /path/to/extracted/source \
  --manifest nuc_baseline/20260814/metadata/source-files.sha256
```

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
