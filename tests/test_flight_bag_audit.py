from __future__ import annotations

import hashlib
import json
from pathlib import Path
import subprocess
import sys

import pytest
import yaml


SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"
BUILD_RECEIPT_BYTES = (
    b'{"schema_version":1,"planning_binary_sha256":"'
    + b"9" * 64
    + b'"}\n'
)
sys.path.insert(0, str(SCRIPTS_DIR))
try:
    import flight_bag_audit as flight_bag_audit_module
    from flight_bag_audit import (
        ALL_CANDIDATE_TOPIC,
        ALL_CANDIDATE_TYPE,
        AuditError,
        LEGACY_CORE_TOPIC_TYPES,
        MANUAL_CONTROL_TOPIC_TYPES,
        SHADOW_SELECTION_TOPIC,
        SHADOW_SELECTION_TYPE,
        SHADOW_TOPIC_PREFIX,
        TRACEABILITY_FIELDS,
        audit_bag,
    )
finally:
    sys.path.pop(0)


def _legacy_topics() -> dict[str, str]:
    return {
        **LEGACY_CORE_TOPIC_TYPES,
        **MANUAL_CONTROL_TOPIC_TYPES,
    }


def _write_bag(
    root: Path,
    topic_types: dict[str, str],
    *,
    duration_s: float = 10.0,
    count: int = 20,
    session: dict | None = None,
) -> tuple[Path, Path]:
    bag = root / "flight"
    bag.mkdir()
    storage = bag / "flight_0.db3"
    storage.write_bytes(b"synthetic rosbag storage\n")
    entries = [
        {
            "topic_metadata": {
                "name": name,
                "type": message_type,
                "serialization_format": "cdr",
                "offered_qos_profiles": "",
            },
            "message_count": count,
        }
        for name, message_type in sorted(topic_types.items())
    ]
    metadata = {
        "rosbag2_bagfile_information": {
            "version": 5,
            "storage_identifier": "sqlite3",
            "duration": {"nanoseconds": int(duration_s * 1_000_000_000)},
            "starting_time": {"nanoseconds_since_epoch": 1_788_137_222_000_000_000},
            "message_count": count * len(entries),
            "topics_with_message_count": entries,
            "relative_file_paths": [storage.name],
        }
    }
    metadata_path = bag / "metadata.yaml"
    metadata_path.write_text(
        yaml.safe_dump(metadata, sort_keys=True),
        encoding="utf-8",
    )
    if session is not None:
        session = dict(session)
        session.setdefault("output_path", str(bag))
        session.setdefault(
            "metadata_sha256",
            hashlib.sha256(metadata_path.read_bytes()).hexdigest(),
        )
        session.setdefault(
            "storage_files",
            [{"name": storage.name, "size_bytes": storage.stat().st_size}],
        )
        (root / "flight.session.json").write_text(
            json.dumps(session, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        if "build_receipt_sha256" in session:
            (root / "flight.build.json").write_bytes(BUILD_RECEIPT_BYTES)
    return bag, storage


def _traceable_session(topic_types: dict[str, str]) -> dict:
    values: dict[str, object] = {
        "schema_version": 2,
        "source_git": {
            "repository_root": "/workspace",
            "commit": "a" * 40,
            "dirty": False,
            "status_sha256": hashlib.sha256(b"").hexdigest(),
        },
        "recorded_topics": sorted(topic_types),
        "runtime_image": "sha256:" + "b" * 64,
        "build_receipt_sha256": hashlib.sha256(
            BUILD_RECEIPT_BYTES
        ).hexdigest(),
        "launch_file": "racing_bringup/gate_alignment.launch.py",
        "launch_arguments": {"record_bag": True},
        "parameter_files_sha256": {"px4_interface.yaml": "c" * 64},
        "calibration_sha256": {"camera_imu.yaml": "d" * 64},
        "vehicle_id": "classroom-uav-01",
        "course_profile": "three-plus-three",
    }
    return values


def test_legacy_profile_reports_metrics_hashes_and_traceability_gaps(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    bag, _ = _write_bag(tmp_path, topic_types, session={"schema_version": 1})

    report = audit_bag(bag, "legacy-flight")

    assert report["schema_version"] == 1
    assert report["valid"] is True
    assert report["suitable"] is True
    assert report["reproducible"] is False
    assert report["bag"]["duration_seconds"] == 10.0
    assert report["bag"]["message_count"] == 20 * len(topic_types)
    assert len(report["bag"]["sha256"]) == 64
    assert len(report["bag"]["metadata_sha256"]) == 64
    assert len(report["session"]["sha256"]) == 64
    assert report["topics"] == sorted(report["topics"], key=lambda topic: topic["name"])
    state = next(topic for topic in report["topics"] if topic["name"] == "/offboard_mission/state")
    assert state == {
        "message_count": 20,
        "name": "/offboard_mission/state",
        "rate_hz": 2.0,
        "type": "std_msgs/msg/String",
    }
    assert report["evidence"]["manual_control"]["complete"] is True
    assert report["evidence"]["all_candidates"]["present"] is False
    assert report["evidence"]["planner_shadow"]["topics"] == []
    assert report["traceability"]["missing_fields"] == sorted(TRACEABILITY_FIELDS)


def test_shadow_profile_requires_typed_candidates_and_shadow_output(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    topic_types[ALL_CANDIDATE_TOPIC] = "std_msgs/msg/String"
    bag, _ = _write_bag(tmp_path, topic_types)

    report = audit_bag(bag, "shadow-planner")

    assert report["valid"] is True
    assert report["suitable"] is False
    assert report["requirements"]["type_mismatches"] == [
        {
            "actual_type": "std_msgs/msg/String",
            "expected_type": ALL_CANDIDATE_TYPE,
            "name": ALL_CANDIDATE_TOPIC,
        }
    ]
    assert report["evidence"]["all_candidates"]["type_matches"] is False
    assert report["evidence"]["planner_shadow"]["required"] is True
    assert report["evidence"]["planner_shadow"]["topics"] == []
    assert f"missing_topic_prefix:{SHADOW_TOPIC_PREFIX}" in report["problems"]["profile"]


def test_shadow_profile_accepts_candidates_and_sorted_shadow_topics(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    topic_types.update(
        {
            ALL_CANDIDATE_TOPIC: ALL_CANDIDATE_TYPE,
            SHADOW_SELECTION_TOPIC: SHADOW_SELECTION_TYPE,
            f"{SHADOW_TOPIC_PREFIX}trajectory": "nav_msgs/msg/Path",
            "/tf": "tf2_msgs/msg/TFMessage",
            "/tf_static": "tf2_msgs/msg/TFMessage",
        }
    )
    bag, _ = _write_bag(
        tmp_path,
        topic_types,
        session=_traceable_session(topic_types),
    )

    report = audit_bag(bag, "shadow-planner")

    assert report["valid"] is True
    assert report["suitable"] is True
    assert report["reproducible"] is False
    assert report["problems"] == {
        "integrity": [],
        "profile": [],
        "traceability": ["build_receipt_schema_unsupported"],
    }
    assert (
        report["session"][
            "build_receipt_schema_supported_for_reproducibility"
        ]
        is False
    )
    assert report["evidence"]["planner_shadow"]["topics"] == [
        SHADOW_SELECTION_TOPIC,
        f"{SHADOW_TOPIC_PREFIX}trajectory",
    ]


def test_shadow_heartbeat_does_not_substitute_for_typed_selection(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    topic_types.update(
        {
            ALL_CANDIDATE_TOPIC: ALL_CANDIDATE_TYPE,
            f"{SHADOW_TOPIC_PREFIX}heartbeat": "std_msgs/msg/String",
            "/tf": "tf2_msgs/msg/TFMessage",
            "/tf_static": "tf2_msgs/msg/TFMessage",
        }
    )
    bag, _ = _write_bag(
        tmp_path,
        topic_types,
        session=_traceable_session(topic_types),
    )

    report = audit_bag(bag, "shadow-planner")

    assert report["valid"] is True
    assert report["suitable"] is False
    assert SHADOW_SELECTION_TOPIC in report["requirements"]["missing_topics"]
    assert (
        f"missing_topic:{SHADOW_SELECTION_TOPIC}"
        in report["problems"]["profile"]
    )


def test_actual_v2_manifest_git_shape_is_recognized_but_not_overclaimed(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    actual_v2 = {
        "schema_version": 2,
        "source_git": {
            "repository_root": "/workspace",
            "commit": "a" * 40,
            "dirty": False,
            "status_sha256": hashlib.sha256(b"").hexdigest(),
        },
        "recorded_topics": sorted(
            [*topic_types, "/configured/but-not-published"]
        ),
    }
    bag, _ = _write_bag(tmp_path, topic_types, session=actual_v2)

    report = audit_bag(bag, "legacy-flight")

    recorder_v2_fields = {
        "recorded_topics",
        "source_git.commit",
        "source_git.dirty",
        "source_git.repository_root",
        "source_git.status_sha256",
    }
    assert recorder_v2_fields.issubset(report["traceability"]["present_fields"])
    assert report["session"]["recorded_topics_match"] is False
    assert report["session"]["recorded_topics_cover_metadata"] is True
    assert report["traceability"]["missing_fields"] == sorted(
        set(TRACEABILITY_FIELDS) - recorder_v2_fields
    )
    assert report["valid"] is True
    assert report["suitable"] is True
    assert report["reproducible"] is False


def test_recorder_declared_invalid_bag_is_an_integrity_failure(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    session = _traceable_session(topic_types)
    session.update(
        {
            "bag_valid": False,
            "bag_reindexed": True,
            "forced_termination": True,
        }
    )
    bag, _ = _write_bag(tmp_path, topic_types, session=session)

    report = audit_bag(bag, "legacy-flight")

    assert report["session"]["bag_valid"] is False
    assert report["session"]["bag_reindexed"] is True
    assert report["session"]["forced_termination"] is True
    assert "session_bag_validation_failed" in report["problems"]["integrity"]
    assert report["session"]["integrity_complete"] is False
    assert report["valid"] is False
    assert report["suitable"] is False
    assert report["reproducible"] is False


def test_failed_or_forced_capture_is_not_suitable_for_causal_analysis(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    session = _traceable_session(topic_types)
    session.update(
        {
            "bag_valid": True,
            "bag_reindexed": True,
            "forced_termination": True,
            "recorder_exit_code": -9,
            "terminal_state": "aborted: recorder was killed",
        }
    )
    bag, _ = _write_bag(tmp_path, topic_types, session=session)

    report = audit_bag(bag, "legacy-flight")

    assert report["valid"] is True
    assert report["session"]["capture_complete"] is False
    assert report["session"]["recorder_exit_code"] == -9
    assert report["session"]["terminal_state"] == (
        "aborted: recorder was killed"
    )
    assert report["problems"]["profile"] == [
        "capture_forced_termination",
        "capture_recorder_exit_code:-9",
    ]
    assert report["suitable"] is False
    assert report["reproducible"] is False


def test_dirty_source_tree_is_identified_not_called_reproducible(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    session = _traceable_session(topic_types)
    session["source_git"]["dirty"] = True
    session["source_git"]["status_sha256"] = hashlib.sha256(
        b" M source.cpp\n"
    ).hexdigest()
    bag, _ = _write_bag(tmp_path, topic_types, session=session)

    report = audit_bag(bag, "legacy-flight")

    assert report["valid"] is True
    assert report["suitable"] is True
    assert report["traceability"]["complete"] is True
    assert report["traceability"]["source_clean"] is False
    assert report["reproducible"] is False
    assert report["problems"]["traceability"] == [
        "build_receipt_schema_unsupported",
        "source_git_dirty_without_retained_patch",
    ]


def test_malformed_traceability_values_never_count_as_reproducible(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    session = _traceable_session(topic_types)
    session["source_git"] = {
        "repository_root": {"not": "a path"},
        "commit": "not-a-commit",
        "dirty": False,
        "status_sha256": "x",
    }
    session["runtime_image"] = "latest"
    session["build_receipt_sha256"] = "receipt"
    session["parameter_files_sha256"] = {"params.yaml": "bad"}
    session["calibration_sha256"] = {"calibration.yaml": "also-bad"}
    session["launch_file"] = {"not": "a path"}
    session["vehicle_id"] = 42
    session["course_profile"] = True
    bag, _ = _write_bag(tmp_path, topic_types, session=session)

    report = audit_bag(bag, "legacy-flight")

    assert report["valid"] is True
    assert report["suitable"] is True
    assert report["traceability"]["complete"] is True
    assert report["traceability"]["values_valid"] is False
    assert report["reproducible"] is False
    assert report["problems"]["traceability"] == [
        "build_receipt_schema_unsupported",
        "build_receipt_sha256_invalid",
        "calibration_sha256_invalid",
        "course_profile_invalid",
        "launch_file_invalid",
        "parameter_files_sha256_invalid",
        "repository_root_invalid",
        "runtime_image_digest_invalid",
        "source_git_commit_invalid",
        "source_git_status_sha256_invalid",
        "vehicle_id_invalid",
    ]


def test_retained_build_receipt_must_match_the_declared_hash(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    session = _traceable_session(topic_types)
    session["build_receipt_sha256"] = "0" * 64
    bag, _ = _write_bag(tmp_path, topic_types, session=session)

    report = audit_bag(bag, "legacy-flight")

    assert report["session"]["build_receipt_present"] is True
    assert report["session"]["build_receipt_sha256_matches"] is False
    assert report["traceability"]["values_valid"] is False
    assert report["reproducible"] is False
    assert "build_receipt_sha256_mismatch" in report["problems"]["traceability"]


def test_arbitrary_hashed_build_receipt_cannot_enable_reproducibility(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    bag, _ = _write_bag(
        tmp_path,
        topic_types,
        session=_traceable_session(topic_types),
    )

    report = audit_bag(bag, "legacy-flight")

    assert report["session"]["build_receipt_sha256_matches"] is True
    assert (
        report["session"][
            "build_receipt_schema_supported_for_reproducibility"
        ]
        is False
    )
    assert "build_receipt_schema_unsupported" in (
        report["problems"]["traceability"]
    )
    assert report["traceability"]["values_valid"] is False
    assert report["reproducible"] is False


def test_unknown_session_schema_is_inventory_only_not_reproducible(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    session = _traceable_session(topic_types)
    session["schema_version"] = 999
    bag, _ = _write_bag(tmp_path, topic_types, session=session)

    report = audit_bag(bag, "legacy-flight")

    assert report["valid"] is True
    assert report["suitable"] is True
    assert report["session"]["schema_version"] == 999
    assert report["session"]["schema_supported_for_reproducibility"] is False
    assert report["reproducible"] is False
    assert report["problems"]["traceability"] == [
        "build_receipt_schema_unsupported",
        "session_schema_version_unsupported",
    ]


def test_container_to_host_relocation_is_not_an_integrity_failure(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    session = _traceable_session(topic_types)
    session["output_path"] = (
        "/root/docker_ws/flight_data/rosbags/2026-08-31/flight"
    )
    bag, _ = _write_bag(tmp_path, topic_types, session=session)

    report = audit_bag(bag, "legacy-flight")

    assert report["session"]["output_path_matches"] is False
    assert "session_output_path_mismatch" not in report["problems"]["integrity"]
    assert report["valid"] is True
    assert report["suitable"] is True


def test_missing_declared_artifact_hash_blocks_reproducibility_only(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    bag, _ = _write_bag(
        tmp_path,
        topic_types,
        session=_traceable_session(topic_types),
    )
    session_path = tmp_path / "flight.session.json"
    manifest = json.loads(session_path.read_text(encoding="utf-8"))
    manifest.pop("metadata_sha256")
    session_path.write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )

    report = audit_bag(bag, "legacy-flight")

    assert report["valid"] is True
    assert report["suitable"] is True
    assert report["traceability"]["complete"] is True
    assert report["session"]["integrity_complete"] is False
    assert report["reproducible"] is False


def test_actual_storage_with_empty_metadata_file_list_is_invalid(
    tmp_path: Path,
) -> None:
    bag, _ = _write_bag(tmp_path, _legacy_topics())
    metadata_path = bag / "metadata.yaml"
    metadata = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
    metadata["rosbag2_bagfile_information"]["relative_file_paths"] = []
    metadata_path.write_text(
        yaml.safe_dump(metadata, sort_keys=True),
        encoding="utf-8",
    )

    report = audit_bag(bag, "legacy-flight")

    assert report["valid"] is False
    assert "unlisted_storage_file:flight_0.db3" in report["problems"]["integrity"]


def test_fractional_yaml_message_count_is_rejected(tmp_path: Path) -> None:
    bag, _ = _write_bag(tmp_path, _legacy_topics())
    metadata_path = bag / "metadata.yaml"
    metadata = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
    entries = metadata["rosbag2_bagfile_information"]["topics_with_message_count"]
    entries[0]["message_count"] = 1.5
    metadata_path.write_text(
        yaml.safe_dump(metadata, sort_keys=True),
        encoding="utf-8",
    )

    with pytest.raises(AuditError, match="must be a non-negative integer"):
        audit_bag(bag, "legacy-flight")


def test_manual_control_evidence_is_not_inferred_from_vehicle_status(
    tmp_path: Path,
) -> None:
    bag, _ = _write_bag(tmp_path, dict(LEGACY_CORE_TOPIC_TYPES))

    report = audit_bag(bag, "legacy-flight")

    expected_missing = sorted(MANUAL_CONTROL_TOPIC_TYPES)
    assert report["evidence"]["manual_control"] == {
        "complete": False,
        "missing_topics": expected_missing,
        "present_topics": [],
        "required_topics": sorted(MANUAL_CONTROL_TOPIC_TYPES),
    }
    assert report["requirements"]["missing_topics"] == expected_missing
    assert report["suitable"] is False


def test_audit_is_read_only_and_detects_session_hash_mismatch(
    tmp_path: Path,
) -> None:
    bag, storage = _write_bag(
        tmp_path,
        _legacy_topics(),
        session={"schema_version": 1, "metadata_sha256": "0" * 64},
    )
    metadata = bag / "metadata.yaml"
    session = tmp_path / "flight.session.json"
    before = {
        path: (path.read_bytes(), path.stat().st_mtime_ns)
        for path in (metadata, storage, session)
    }

    first = audit_bag(bag, "legacy-flight")
    second = audit_bag(bag, "legacy-flight")

    assert first == second
    assert first["valid"] is False
    assert first["session"]["metadata_sha256_matches"] is False
    assert "session_metadata_sha256_mismatch" in first["problems"]["integrity"]
    for path, (contents, mtime_ns) in before.items():
        assert path.read_bytes() == contents
        assert path.stat().st_mtime_ns == mtime_ns


def test_fractional_session_storage_size_is_rejected_not_truncated(
    tmp_path: Path,
) -> None:
    topic_types = _legacy_topics()
    bag, storage = _write_bag(
        tmp_path,
        topic_types,
        session=_traceable_session(topic_types),
    )
    session_path = tmp_path / "flight.session.json"
    manifest = json.loads(session_path.read_text(encoding="utf-8"))
    manifest["storage_files"][0]["size_bytes"] = storage.stat().st_size + 0.5
    session_path.write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )

    report = audit_bag(bag, "legacy-flight")

    assert report["session"]["storage_files_match"] is False
    assert report["session"]["integrity_complete"] is False
    assert report["valid"] is False
    assert report["reproducible"] is False


def test_cli_emits_byte_stable_sorted_json_without_ros(tmp_path: Path) -> None:
    topic_types = _legacy_topics()
    bag, _ = _write_bag(
        tmp_path,
        topic_types,
        session=_traceable_session(topic_types),
    )
    script = SCRIPTS_DIR / "flight_bag_audit.py"
    command = [
        sys.executable,
        str(script),
        str(bag),
        "--profile",
        "legacy-flight",
    ]

    first = subprocess.run(command, check=False, capture_output=True, text=True)
    second = subprocess.run(command, check=False, capture_output=True, text=True)

    assert first.returncode == 1
    assert first.stderr == ""
    assert first.stdout == second.stdout
    assert first.stdout.endswith("\n")
    assert json.loads(first.stdout)["profile"] == "legacy-flight"
    assert first.stdout.startswith("{\n  \"bag\"")


def test_cli_returns_structured_json_for_missing_metadata(tmp_path: Path) -> None:
    bag = tmp_path / "not-a-bag"
    bag.mkdir()
    script = SCRIPTS_DIR / "flight_bag_audit.py"

    result = subprocess.run(
        [
            sys.executable,
            str(script),
            str(bag),
            "--profile",
            "legacy-flight",
        ],
        check=False,
        capture_output=True,
        text=True,
    )

    payload = json.loads(result.stdout)
    assert result.returncode == 2
    assert result.stderr == ""
    assert payload == {
        "error": "metadata.yaml is missing",
        "profile": "legacy-flight",
        "reproducible": False,
        "schema_version": 1,
        "suitable": False,
        "valid": False,
    }


def test_cli_converts_filesystem_errors_to_structured_json(
    tmp_path: Path,
    monkeypatch,
    capsys,
) -> None:
    bag = tmp_path / "unreadable-bag"
    bag.mkdir()

    def raise_permission_error(*_args, **_kwargs):
        raise PermissionError("synthetic permission denial")

    monkeypatch.setattr(
        flight_bag_audit_module,
        "audit_bag",
        raise_permission_error,
    )

    return_code = flight_bag_audit_module.main(
        [str(bag), "--profile", "legacy-flight"]
    )
    captured = capsys.readouterr()

    assert return_code == 2
    assert captured.err == ""
    assert json.loads(captured.out) == {
        "error": "cannot read bag evidence: synthetic permission denial",
        "profile": "legacy-flight",
        "reproducible": False,
        "schema_version": 1,
        "suitable": False,
        "valid": False,
    }
