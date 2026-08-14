from __future__ import annotations

import hashlib
from pathlib import Path
import subprocess
import sys


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
VERIFIER = REPOSITORY_ROOT / "scripts" / "verify_nuc_baseline.py"


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    digest.update(path.read_bytes())
    return digest.hexdigest()


def _write_manifest(root: Path, manifest: Path) -> None:
    entries = []
    for path in sorted(item for item in root.rglob("*") if item.is_file()):
        relative_path = path.relative_to(root).as_posix()
        entries.append(f"{_sha256(path)}  {relative_path}\n")
    manifest.write_text("".join(entries), encoding="utf-8")


def _run_verifier(
    root: Path,
    manifest: Path,
    *extra_arguments: str,
) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [
            sys.executable,
            str(VERIFIER),
            "--root",
            str(root),
            "--manifest",
            str(manifest),
            *extra_arguments,
        ],
        check=False,
        capture_output=True,
        text=True,
    )


def test_verifier_accepts_an_exact_snapshot(tmp_path: Path) -> None:
    snapshot = tmp_path / "snapshot"
    snapshot.mkdir()
    (snapshot / "flight config.yaml").write_text("armed: false\n", encoding="utf-8")
    nested = snapshot / "src"
    nested.mkdir()
    (nested / "controller.cpp").write_bytes(b"controller\x00source\n")
    manifest = tmp_path / "source-files.sha256"
    _write_manifest(snapshot, manifest)

    result = _run_verifier(snapshot, manifest)

    assert result.returncode == 0, result.stderr
    assert "verified 2 files" in result.stdout


def test_verifier_reports_modified_missing_and_unexpected_files(tmp_path: Path) -> None:
    snapshot = tmp_path / "snapshot"
    snapshot.mkdir()
    modified = snapshot / "modified.txt"
    missing = snapshot / "missing.txt"
    modified.write_text("before\n", encoding="utf-8")
    missing.write_text("present\n", encoding="utf-8")
    manifest = tmp_path / "source-files.sha256"
    _write_manifest(snapshot, manifest)

    modified.write_text("after\n", encoding="utf-8")
    missing.unlink()
    (snapshot / "unexpected.txt").write_text("extra\n", encoding="utf-8")

    result = _run_verifier(snapshot, manifest)

    assert result.returncode == 1
    assert "modified: modified.txt" in result.stderr
    assert "missing: missing.txt" in result.stderr
    assert "unexpected: unexpected.txt" in result.stderr


def test_verifier_rejects_paths_outside_the_snapshot(tmp_path: Path) -> None:
    snapshot = tmp_path / "snapshot"
    snapshot.mkdir()
    manifest = tmp_path / "source-files.sha256"
    manifest.write_text(f"{'0' * 64}  ../escape.txt\n", encoding="utf-8")

    result = _run_verifier(snapshot, manifest)

    assert result.returncode == 2
    assert "unsafe manifest path" in result.stderr


def test_verifier_can_check_a_protected_subset(tmp_path: Path) -> None:
    repository = tmp_path / "repository"
    repository.mkdir()
    protected = repository / "flight.yaml"
    protected.write_text("altitude: 0.5\n", encoding="utf-8")
    manifest = tmp_path / "flight-baseline.sha256"
    _write_manifest(repository, manifest)
    (repository / "new-mission.yaml").write_text("altitude: 1.5\n", encoding="utf-8")

    result = _run_verifier(repository, manifest, "--allow-unexpected")

    assert result.returncode == 0, result.stderr
    assert "verified 1 files" in result.stdout

    protected.write_text("altitude: 0.6\n", encoding="utf-8")
    result = _run_verifier(repository, manifest, "--allow-unexpected")

    assert result.returncode == 1
    assert "modified: flight.yaml" in result.stderr


def test_active_flight_baseline_is_unchanged_after_root_src_move() -> None:
    metadata = REPOSITORY_ROOT / "nuc_baseline" / "20260814" / "metadata"

    result = _run_verifier(
        REPOSITORY_ROOT,
        metadata / "flight-baseline.sha256",
        "--allow-unexpected",
    )
    assert result.returncode == 0, result.stderr
    assert "verified 28 files" in result.stdout


def test_root_manifest_preserves_import_hashes_except_reviewed_nuc_update() -> None:
    metadata = REPOSITORY_ROOT / "nuc_baseline" / "20260814" / "metadata"

    def entries(name: str) -> dict[str, str]:
        return {
            path: digest
            for digest, path in (
                line.split("  ", 1)
                for line in (metadata / name).read_text(encoding="utf-8").splitlines()
            )
        }

    imported = entries("flight-baseline-import.sha256")
    active = entries("flight-baseline.sha256")
    remapped = {
        (path.removeprefix("ros2_ws/") if path.startswith("ros2_ws/src/") else path): digest
        for path, digest in imported.items()
    }

    reviewed_nuc_update = {
        "src/uav_bringup/launch/hardware.launch.py":
            "48c72551c0d5d0daf503d9c36dbabeb6bdc43db27858a5ec2136cf55e5f51189",
        "src/uav_controller/launch/offboard_mission.launch.py":
            "c4abaf06d2f4a2f2a1c530affae68278dbefb4f6af0affce01bf5659bc9d95cc",
    }

    assert len(imported) == len(active) == 28
    assert active.keys() == remapped.keys()
    assert {
        path: digest
        for path, digest in active.items()
        if digest != remapped[path]
    } == reviewed_nuc_update
    assert len((metadata / "legacy-baseline.sha256").read_text().splitlines()) == 126
