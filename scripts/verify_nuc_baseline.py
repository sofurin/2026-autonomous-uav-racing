#!/usr/bin/env python3
"""Verify an extracted NUC snapshot against a SHA-256 manifest."""

from __future__ import annotations

import argparse
import hashlib
from pathlib import Path, PurePosixPath
import re
import sys


SHA256_LINE = re.compile(r"^([0-9a-fA-F]{64})  (.+)$")


class ManifestError(ValueError):
    """Raised when a manifest cannot safely describe a snapshot."""


def _parse_manifest(manifest: Path) -> dict[str, str]:
    entries: dict[str, str] = {}
    try:
        lines = manifest.read_text(encoding="utf-8").splitlines()
    except (OSError, UnicodeError) as error:
        raise ManifestError(f"cannot read manifest: {error}") from error

    for line_number, line in enumerate(lines, start=1):
        if not line:
            continue
        match = SHA256_LINE.fullmatch(line)
        if match is None:
            raise ManifestError(f"invalid manifest line {line_number}")

        expected_hash, relative_name = match.groups()
        relative_path = PurePosixPath(relative_name)
        if (
            relative_path.is_absolute()
            or relative_name in {"", "."}
            or any(part in {"", ".", ".."} for part in relative_path.parts)
        ):
            raise ManifestError(f"unsafe manifest path: {relative_name}")
        normalized_name = relative_path.as_posix()
        if normalized_name in entries:
            raise ManifestError(f"duplicate manifest path: {normalized_name}")
        entries[normalized_name] = expected_hash.lower()

    if not entries:
        raise ManifestError("manifest contains no files")
    return entries


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def verify_snapshot(
    root: Path,
    manifest: Path,
    *,
    allow_unexpected: bool = False,
) -> list[str]:
    if not root.is_dir():
        raise ManifestError(f"snapshot root is not a directory: {root}")
    entries = _parse_manifest(manifest)

    actual_files: dict[str, Path] = {}
    unexpected_links: list[str] = []
    for path in root.rglob("*"):
        relative_name = path.relative_to(root).as_posix()
        if path.is_symlink():
            unexpected_links.append(relative_name)
        elif path.is_file():
            actual_files[relative_name] = path

    problems: list[str] = []
    expected_names = set(entries)
    actual_names = set(actual_files)
    for relative_name in sorted(expected_names - actual_names):
        problems.append(f"missing: {relative_name}")
    if not allow_unexpected:
        for relative_name in sorted(actual_names - expected_names):
            problems.append(f"unexpected: {relative_name}")
        for relative_name in sorted(unexpected_links):
            problems.append(f"unexpected symlink: {relative_name}")
    for relative_name in sorted(expected_names & actual_names):
        actual_hash = _sha256(actual_files[relative_name])
        if actual_hash != entries[relative_name]:
            problems.append(f"modified: {relative_name}")
    return problems


def _argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument(
        "--allow-unexpected",
        action="store_true",
        help="verify only manifest entries and permit other files below root",
    )
    return parser


def main() -> int:
    arguments = _argument_parser().parse_args()
    try:
        entries = _parse_manifest(arguments.manifest)
        problems = verify_snapshot(
            arguments.root,
            arguments.manifest,
            allow_unexpected=arguments.allow_unexpected,
        )
    except ManifestError as error:
        print(error, file=sys.stderr)
        return 2

    if problems:
        for problem in problems:
            print(problem, file=sys.stderr)
        return 1
    print(f"verified {len(entries)} files")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
