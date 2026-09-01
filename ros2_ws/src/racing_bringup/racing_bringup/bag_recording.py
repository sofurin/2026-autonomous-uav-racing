import hashlib
import json
import math
import os
import signal
import subprocess
from contextlib import contextmanager
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional, Sequence


@dataclass
class BagStopPolicy:
    stop_delay_s: float
    deadline_s: Optional[float] = None
    maximum_duration_s: Optional[float] = None
    started_s: Optional[float] = None
    stop_reason: Optional[str] = None

    def start(self, now_s: float) -> None:
        if not math.isfinite(now_s):
            raise ValueError("recording start time must be finite")
        if self.started_s is not None:
            raise RuntimeError("recording stop policy was already started")
        if self.maximum_duration_s is not None and (
            not math.isfinite(self.maximum_duration_s)
            or self.maximum_duration_s <= 0.0
        ):
            raise ValueError("maximum recording duration must be positive")
        self.started_s = now_s

    def observe_state(self, state: str, now_s: float) -> None:
        terminal_state = state.partition(":")[0].strip().lower()
        is_terminal = terminal_state in {"complete", "aborted"}
        if is_terminal and self.deadline_s is None:
            self.deadline_s = now_s + max(0.0, self.stop_delay_s)

    def should_stop(self, now_s: float) -> bool:
        terminal_due = self.deadline_s is not None and now_s >= self.deadline_s
        duration_due = (
            self.maximum_duration_s is not None
            and self.started_s is not None
            and now_s >= self.started_s + self.maximum_duration_s
        )
        if not terminal_due and not duration_due:
            return False
        duration_deadline = (
            self.started_s + self.maximum_duration_s
            if self.started_s is not None
            and self.maximum_duration_s is not None
            else None
        )
        if duration_due and (
            self.deadline_s is None or duration_deadline <= self.deadline_s
        ):
            self.stop_reason = "maximum_duration"
        else:
            self.stop_reason = "terminal_state"
        return True


@dataclass(frozen=True)
class ProcessStopResult:
    exit_code: Optional[int]
    forced_termination: bool


@dataclass(frozen=True)
class BagValidationResult:
    valid: bool
    reindexed: bool
    detail: str


@dataclass(frozen=True)
class GitProvenance:
    repository_root: Optional[str]
    commit: Optional[str]
    dirty: Optional[bool]
    status_sha256: Optional[str]


def collect_git_provenance(
    source_path: Path,
    run_command=subprocess.run,
    timeout_s: float = 5.0,
) -> GitProvenance:
    """Describe the enclosing worktree without changing Git or its files."""
    source_path = Path(source_path).resolve()
    cursor = source_path if source_path.is_dir() else source_path.parent
    repository_root = next(
        (
            candidate
            for candidate in (cursor, *cursor.parents)
            if (candidate / ".git").exists()
        ),
        None,
    )
    if repository_root is None:
        return GitProvenance(None, None, None, None)

    def run_git(arguments):
        return run_command(
            [
                "git",
                "--no-optional-locks",
                "-c",
                f"safe.directory={repository_root}",
                "-C",
                str(repository_root),
                *arguments,
            ],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )

    try:
        revision = run_git(["rev-parse", "HEAD"])
    except (OSError, subprocess.TimeoutExpired):
        return GitProvenance(str(repository_root), None, None, None)

    commit = revision.stdout.strip() if revision.returncode == 0 else None
    try:
        status = run_git(
            ["status", "--porcelain=v1", "--untracked-files=all"]
        )
    except (OSError, subprocess.TimeoutExpired):
        return GitProvenance(str(repository_root), commit, None, None)

    if status.returncode != 0:
        return GitProvenance(str(repository_root), commit, None, None)
    status_text = status.stdout
    return GitProvenance(
        repository_root=str(repository_root),
        commit=commit,
        dirty=bool(status_text),
        status_sha256=hashlib.sha256(status_text.encode("utf-8")).hexdigest(),
    )


def stop_process_group(
    process,
    interrupt_timeout_s: float = 30.0,
    terminate_timeout_s: float = 5.0,
    kill_group=os.killpg,
) -> ProcessStopResult:
    """Stop ros2 bag and all of its children so metadata is flushed."""
    if process.poll() is not None:
        return ProcessStopResult(process.returncode, False)

    forced_termination = False
    try:
        kill_group(process.pid, signal.SIGINT)
    except ProcessLookupError:
        process.wait(timeout=interrupt_timeout_s)
        return ProcessStopResult(process.returncode, False)

    try:
        process.wait(timeout=interrupt_timeout_s)
    except subprocess.TimeoutExpired:
        forced_termination = True
        kill_group(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=terminate_timeout_s)
        except subprocess.TimeoutExpired:
            kill_group(process.pid, signal.SIGKILL)
            process.wait(timeout=terminate_timeout_s)
    return ProcessStopResult(process.returncode, forced_termination)


@contextmanager
def recording_process_initialization_guard(
    process,
    stop_process=stop_process_group,
):
    """Stop a started rosbag child if recorder construction cannot finish."""
    try:
        yield process
    except BaseException:
        stop_process(process)
        raise


def validate_bag_artifact(
    output_path: Path,
    run_command=subprocess.run,
    timeout_s: float = 30.0,
) -> BagValidationResult:
    """Reindex an interrupted bag when needed, then ask rosbag to open it."""
    output_path = Path(output_path)
    if not output_path.is_dir():
        return BagValidationResult(False, False, "bag directory is missing")

    storage_files = _storage_files(output_path)
    reindexed = False
    if not (output_path / "metadata.yaml").is_file() and storage_files:
        try:
            reindex = run_command(
                ["ros2", "bag", "reindex", str(output_path)],
                capture_output=True,
                text=True,
                timeout=timeout_s,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as error:
            return BagValidationResult(False, False, str(error))
        reindexed = reindex.returncode == 0
        if not reindexed:
            detail = reindex.stderr.strip() or reindex.stdout.strip()
            return BagValidationResult(False, False, detail)

    try:
        info = run_command(
            ["ros2", "bag", "info", str(output_path)],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        return BagValidationResult(False, reindexed, str(error))
    detail = info.stderr.strip() or info.stdout.strip()
    return BagValidationResult(info.returncode == 0, reindexed, detail)


def write_bag_session_manifest(
    output_path: Path,
    terminal_state: Optional[str],
    recorder_exit_code: Optional[int],
    forced_termination: bool,
    validation: BagValidationResult,
    source_git: Optional[GitProvenance] = None,
    recorded_topics: Optional[Sequence[str]] = None,
) -> Path:
    """Persist a small audit record outside the rosbag directory itself."""
    output_path = Path(output_path)
    metadata_path = output_path / "metadata.yaml"
    metadata_sha256 = None
    if metadata_path.is_file():
        metadata_sha256 = hashlib.sha256(metadata_path.read_bytes()).hexdigest()
    storage_files = [
        {"name": path.name, "size_bytes": path.stat().st_size}
        for path in _storage_files(output_path)
    ]
    manifest = {
        "schema_version": 2,
        "closed_at_utc": datetime.now(timezone.utc).isoformat(),
        "output_path": str(output_path),
        "terminal_state": terminal_state,
        "recorder_exit_code": recorder_exit_code,
        "forced_termination": forced_termination,
        "bag_valid": validation.valid,
        "bag_reindexed": validation.reindexed,
        "validation_detail": validation.detail,
        "metadata_sha256": metadata_sha256,
        "storage_files": storage_files,
        "source_git": asdict(source_git) if source_git is not None else None,
        "recorded_topics": list(recorded_topics or []),
    }
    manifest_path = output_path.parent / f"{output_path.name}.session.json"
    temporary_path = manifest_path.with_suffix(manifest_path.suffix + ".tmp")
    temporary_path.write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    temporary_path.replace(manifest_path)
    return manifest_path


def _storage_files(output_path: Path):
    supported_endings = (".db3", ".db3.zstd", ".mcap", ".mcap.zstd")
    return sorted(
        path
        for path in output_path.iterdir()
        if path.is_file() and path.name.endswith(supported_endings)
    )
