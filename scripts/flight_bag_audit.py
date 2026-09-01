#!/usr/bin/env python3
"""Audit retained flight rosbag2 artifacts without opening message storage.

The auditor only reads ``metadata.yaml``, storage bytes for hashing, and the
optional adjacent ``<bag-name>.session.json`` / ``<bag-name>.build.json``
sidecars. It does not import ROS, open a rosbag database, deserialize messages,
or modify the input directory.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import re
from typing import Any, Iterable

import yaml


SCHEMA_VERSION = 1
ALL_CANDIDATE_TOPIC = "/perception/gates/detections"
ALL_CANDIDATE_TYPE = "racing_interfaces/msg/GateDetectionArray"
SHADOW_TOPIC_PREFIX = "/planning/shadow/"
SHADOW_SELECTION_TOPIC = f"{SHADOW_TOPIC_PREFIX}selection"
SHADOW_SELECTION_TYPE = "racing_interfaces/msg/PlannerShadowSelection"
SHADOW_FRAME_TOPIC_TYPES = {
    "/tf": "tf2_msgs/msg/TFMessage",
    "/tf_static": "tf2_msgs/msg/TFMessage",
}

# This is the minimum retained evidence needed to compare the legacy
# single-target detector/controller behaviour across flights.  Topic rates are
# reported, not judged against an invented flight-rate threshold.
LEGACY_CORE_TOPIC_TYPES = {
    "/px4/imu": "sensor_msgs/msg/Imu",
    "/ov_msckf/odomimu": "nav_msgs/msg/Odometry",
    "/uav/vio_sanity_ok": "std_msgs/msg/Bool",
    "/uav/vio_prediction_error_ratio": "std_msgs/msg/Float64",
    "/fmu/out/vehicle_status_v1": "px4_msgs/msg/VehicleStatus",
    "/fmu/out/vehicle_local_position_v1": "px4_msgs/msg/VehicleLocalPosition",
    "/fmu/out/failsafe_flags": "px4_msgs/msg/FailsafeFlags",
    "/fmu/out/vehicle_command_ack": "px4_msgs/msg/VehicleCommandAck",
    "/fmu/in/trajectory_setpoint": "px4_msgs/msg/TrajectorySetpoint",
    "/fmu/in/offboard_control_mode": "px4_msgs/msg/OffboardControlMode",
    "/fmu/in/vehicle_command": "px4_msgs/msg/VehicleCommand",
    "/perception/square_gate/guidance_error": "geometry_msgs/msg/Vector3Stamped",
    "/perception/square_gate/guidance_valid": "std_msgs/msg/Bool",
    "/offboard_mission/state": "std_msgs/msg/String",
    "/offboard_mission/completed_gate_count": "std_msgs/msg/UInt32",
    "/camera/realsense2_camera/depth/camera_info": "sensor_msgs/msg/CameraInfo",
    "/camera/realsense2_camera/depth/image_rect_raw/compressedDepth": (
        "sensor_msgs/msg/CompressedImage"
    ),
}

# VehicleStatus alone cannot establish whether a pilot command, RC loss, or an
# autonomous command caused a mode transition.
MANUAL_CONTROL_TOPIC_TYPES = {
    "/fmu/out/manual_control_setpoint": "px4_msgs/msg/ManualControlSetpoint",
    "/fmu/out/vehicle_control_mode": "px4_msgs/msg/VehicleControlMode",
}

# These additive sidecar fields identify the exact software/configuration that
# produced a flight.  Existing schema-v1 manifests are still readable, but are
# intentionally reported as incomplete for reproducible A/B comparisons.
TRACEABILITY_FIELDS = (
    "source_git.repository_root",
    "source_git.commit",
    "source_git.dirty",
    "source_git.status_sha256",
    "recorded_topics",
    "runtime_image",
    "build_receipt_sha256",
    "launch_file",
    "launch_arguments",
    "parameter_files_sha256",
    "calibration_sha256",
    "vehicle_id",
    "course_profile",
)

TRACEABILITY_ALIASES = {
    "source_git.repository_root": ("repository_root",),
    "source_git.commit": ("repository_commit", "git_commit"),
    "source_git.dirty": ("repository_dirty", "git_dirty"),
    "source_git.status_sha256": (
        "repository_status_sha256",
        "git_status_sha256",
        "status_sha256",
    ),
}

PROFILE_NAMES = ("legacy-flight", "shadow-planner")
STORAGE_SUFFIXES = (".db3", ".db3.zstd", ".mcap", ".mcap.zstd")
# A retained receipt hash proves only which bytes were retained.  Until the
# receipt generator and a schema that inventories the executed overlay and
# binaries land together, no receipt contents are accepted as reproducibility
# evidence.  This deliberately prevents an arbitrary hashed JSON file from
# creating a false-green result.
BUILD_RECEIPT_SCHEMA_SUPPORTED_FOR_REPRODUCIBILITY = False
EMPTY_GIT_STATUS_SHA256 = hashlib.sha256(b"").hexdigest()
HEX_SHA256_PATTERN = re.compile(r"[0-9a-fA-F]{64}\Z")
GIT_COMMIT_PATTERN = re.compile(r"(?:[0-9a-fA-F]{40}|[0-9a-fA-F]{64})\Z")
RUNTIME_IMAGE_PATTERN = re.compile(
    r"(?:[^@\s]+@)?sha256:[0-9a-fA-F]{64}\Z"
)


class AuditError(ValueError):
    """Raised when a directory is not structurally auditable as rosbag2."""


def _sha256_bytes(contents: bytes) -> str:
    return hashlib.sha256(contents).hexdigest()


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _canonical_sha256(value: Any) -> str:
    payload = json.dumps(
        value,
        ensure_ascii=False,
        separators=(",", ":"),
        sort_keys=True,
    ).encode("utf-8")
    return _sha256_bytes(payload)


def _as_nonnegative_int(value: Any, field: str) -> int:
    if isinstance(value, bool):
        raise AuditError(f"{field} must be a non-negative integer")
    if isinstance(value, float) and not value.is_integer():
        raise AuditError(f"{field} must be a non-negative integer")
    try:
        parsed = int(value)
    except (TypeError, ValueError) as error:
        raise AuditError(f"{field} must be a non-negative integer") from error
    if parsed < 0:
        raise AuditError(f"{field} must be a non-negative integer")
    return parsed


def _load_metadata(metadata_path: Path) -> tuple[dict[str, Any], bytes]:
    if not metadata_path.is_file():
        raise AuditError("metadata.yaml is missing")
    contents = metadata_path.read_bytes()
    try:
        metadata = yaml.safe_load(contents)
    except yaml.YAMLError as error:
        raise AuditError("metadata.yaml is not valid YAML") from error
    if not isinstance(metadata, dict):
        raise AuditError("metadata.yaml root must be a mapping")
    info = metadata.get("rosbag2_bagfile_information")
    if not isinstance(info, dict):
        raise AuditError("rosbag2_bagfile_information is missing")
    return info, contents


def _duration_nanoseconds(info: dict[str, Any]) -> int:
    duration = info.get("duration")
    if not isinstance(duration, dict):
        raise AuditError("duration.nanoseconds is missing")
    return _as_nonnegative_int(
        duration.get("nanoseconds"),
        "duration.nanoseconds",
    )


def _topic_inventory(
    info: dict[str, Any], duration_seconds: float
) -> tuple[list[dict[str, Any]], dict[str, dict[str, Any]], list[str]]:
    raw_entries = info.get("topics_with_message_count")
    if not isinstance(raw_entries, list):
        raise AuditError("topics_with_message_count must be a list")

    topics: dict[str, dict[str, Any]] = {}
    integrity_problems: list[str] = []
    for index, entry in enumerate(raw_entries):
        if not isinstance(entry, dict):
            raise AuditError(f"topics_with_message_count[{index}] must be a mapping")
        topic_metadata = entry.get("topic_metadata")
        if not isinstance(topic_metadata, dict):
            raise AuditError(
                f"topics_with_message_count[{index}].topic_metadata must be a mapping"
            )
        name = topic_metadata.get("name")
        message_type = topic_metadata.get("type")
        if not isinstance(name, str) or not name:
            raise AuditError(f"topics_with_message_count[{index}].name is invalid")
        if not isinstance(message_type, str) or not message_type:
            raise AuditError(f"topics_with_message_count[{index}].type is invalid")
        if name in topics:
            integrity_problems.append(f"duplicate_topic:{name}")
            continue
        count = _as_nonnegative_int(
            entry.get("message_count"),
            f"topics_with_message_count[{index}].message_count",
        )
        rate_hz = count / duration_seconds if duration_seconds > 0.0 else 0.0
        topics[name] = {
            "message_count": count,
            "name": name,
            "rate_hz": round(rate_hz, 6),
            "type": message_type,
        }

    ordered = [topics[name] for name in sorted(topics)]
    return ordered, topics, integrity_problems


def _storage_inventory(
    bag_path: Path,
    info: dict[str, Any],
) -> tuple[list[dict[str, Any]], list[str], list[str]]:
    storage_files: list[dict[str, Any]] = []
    problems: list[str] = []
    for path in sorted(bag_path.iterdir(), key=lambda candidate: candidate.name):
        if not path.name.endswith(STORAGE_SUFFIXES):
            continue
        if path.is_symlink():
            problems.append(f"storage_symlink_not_allowed:{path.name}")
            continue
        if not path.is_file():
            continue
        storage_files.append(
            {
                "name": path.name,
                "sha256": _sha256_file(path),
                "size_bytes": path.stat().st_size,
            }
        )

    actual_names = [item["name"] for item in storage_files]
    declared_raw = info.get("relative_file_paths", [])
    if declared_raw is None:
        declared_raw = []
    if not isinstance(declared_raw, list):
        raise AuditError("relative_file_paths must be a list")
    declared_names: list[str] = []
    for index, value in enumerate(declared_raw):
        if not isinstance(value, str) or not value:
            raise AuditError(f"relative_file_paths[{index}] is invalid")
        candidate = Path(value)
        if candidate.is_absolute() or len(candidate.parts) != 1 or candidate.name != value:
            problems.append(f"unsafe_storage_path:{value}")
            continue
        declared_names.append(value)

    for name in sorted(set(declared_names) - set(actual_names)):
        problems.append(f"missing_storage_file:{name}")
    for name in sorted(set(actual_names) - set(declared_names)):
        problems.append(f"unlisted_storage_file:{name}")
    if not storage_files:
        problems.append("missing_storage_file")
    return storage_files, sorted(declared_names), problems


def _required_topic_types(profile: str) -> dict[str, str]:
    if profile not in PROFILE_NAMES:
        raise AuditError(f"unknown profile: {profile}")
    required = {
        **LEGACY_CORE_TOPIC_TYPES,
        **MANUAL_CONTROL_TOPIC_TYPES,
    }
    if profile == "shadow-planner":
        required[ALL_CANDIDATE_TOPIC] = ALL_CANDIDATE_TYPE
        required[SHADOW_SELECTION_TOPIC] = SHADOW_SELECTION_TYPE
        required.update(SHADOW_FRAME_TOPIC_TYPES)
    return required


def _evaluate_requirements(
    topics_by_name: dict[str, dict[str, Any]],
    profile: str,
) -> tuple[dict[str, Any], list[str]]:
    required = _required_topic_types(profile)
    missing_topics: list[str] = []
    empty_topics: list[str] = []
    type_mismatches: list[dict[str, str]] = []
    profile_problems: list[str] = []

    for name, expected_type in sorted(required.items()):
        topic = topics_by_name.get(name)
        if topic is None:
            missing_topics.append(name)
            profile_problems.append(f"missing_topic:{name}")
            continue
        if topic["message_count"] == 0:
            empty_topics.append(name)
            profile_problems.append(f"empty_topic:{name}")
        if topic["type"] != expected_type:
            mismatch = {
                "actual_type": topic["type"],
                "expected_type": expected_type,
                "name": name,
            }
            type_mismatches.append(mismatch)
            profile_problems.append(
                f"type_mismatch:{name}:expected={expected_type}:actual={topic['type']}"
            )

    shadow_topics = sorted(
        name for name in topics_by_name if name.startswith(SHADOW_TOPIC_PREFIX)
    )
    if profile == "shadow-planner" and not any(
        topics_by_name[name]["message_count"] > 0 for name in shadow_topics
    ):
        profile_problems.append(f"missing_topic_prefix:{SHADOW_TOPIC_PREFIX}")

    requirements = {
        "empty_topics": empty_topics,
        "missing_topics": missing_topics,
        "required_topics": [
            {"name": name, "type": message_type}
            for name, message_type in sorted(required.items())
        ],
        "type_mismatches": type_mismatches,
    }
    return requirements, sorted(profile_problems)


def _manual_control_evidence(
    topics_by_name: dict[str, dict[str, Any]],
) -> dict[str, Any]:
    present = sorted(
        name
        for name, expected_type in MANUAL_CONTROL_TOPIC_TYPES.items()
        if name in topics_by_name
        and topics_by_name[name]["message_count"] > 0
        and topics_by_name[name]["type"] == expected_type
    )
    missing = sorted(set(MANUAL_CONTROL_TOPIC_TYPES) - set(present))
    return {
        "complete": not missing,
        "missing_topics": missing,
        "present_topics": present,
        "required_topics": sorted(MANUAL_CONTROL_TOPIC_TYPES),
    }


def _candidate_evidence(topics_by_name: dict[str, dict[str, Any]]) -> dict[str, Any]:
    topic = topics_by_name.get(ALL_CANDIDATE_TOPIC)
    present = topic is not None and topic["message_count"] > 0
    return {
        "expected_type": ALL_CANDIDATE_TYPE,
        "message_count": topic["message_count"] if topic is not None else 0,
        "name": ALL_CANDIDATE_TOPIC,
        "present": present,
        "rate_hz": topic["rate_hz"] if topic is not None else 0.0,
        "type": topic["type"] if topic is not None else None,
        "type_matches": bool(present and topic["type"] == ALL_CANDIDATE_TYPE),
    }


_MISSING = object()


def _path_value(manifest: dict[str, Any], field: str) -> Any:
    value: Any = manifest
    for part in field.split("."):
        if not isinstance(value, dict) or part not in value:
            return _MISSING
        value = value[part]
    return value


def _traceability_value(manifest: dict[str, Any], field: str) -> Any:
    value = _path_value(manifest, field)
    if value is not _MISSING:
        return value
    for alias in TRACEABILITY_ALIASES.get(field, ()):
        value = _path_value(manifest, alias)
        if value is not _MISSING:
            return value
    return _MISSING


def _has_traceability_value(manifest: dict[str, Any], field: str) -> bool:
    value = _traceability_value(manifest, field)
    if value is _MISSING or value is None:
        return False
    if isinstance(value, str):
        return bool(value.strip())
    if isinstance(value, (list, dict, tuple)):
        return bool(value)
    return True


def _valid_sha256(value: Any) -> bool:
    return isinstance(value, str) and HEX_SHA256_PATTERN.fullmatch(value) is not None


def _valid_sha256_map(value: Any) -> bool:
    return (
        isinstance(value, dict)
        and bool(value)
        and all(
            isinstance(path, str)
            and bool(path.strip())
            and _valid_sha256(digest)
            for path, digest in value.items()
        )
    )


def _traceability_value_problems(manifest: dict[str, Any]) -> list[str]:
    problems: list[str] = []

    for field, problem_name in (
        ("source_git.repository_root", "repository_root_invalid"),
        ("launch_file", "launch_file_invalid"),
        ("vehicle_id", "vehicle_id_invalid"),
        ("course_profile", "course_profile_invalid"),
    ):
        value = _traceability_value(manifest, field)
        if value is not _MISSING and value is not None and (
            not isinstance(value, str) or not value.strip()
        ):
            problems.append(problem_name)

    commit = _traceability_value(manifest, "source_git.commit")
    if commit is not _MISSING and commit is not None and (
        not isinstance(commit, str)
        or GIT_COMMIT_PATTERN.fullmatch(commit) is None
    ):
        problems.append("source_git_commit_invalid")

    status_sha256 = _traceability_value(
        manifest, "source_git.status_sha256"
    )
    status_sha256_valid = _valid_sha256(status_sha256)
    if status_sha256 is not _MISSING and status_sha256 is not None and not (
        status_sha256_valid
    ):
        problems.append("source_git_status_sha256_invalid")

    source_dirty = _traceability_value(manifest, "source_git.dirty")
    if source_dirty is not _MISSING and source_dirty is not None and not isinstance(
        source_dirty, bool
    ):
        problems.append("source_git_dirty_invalid")
    elif isinstance(source_dirty, bool) and status_sha256_valid:
        status_is_clean = status_sha256.lower() == EMPTY_GIT_STATUS_SHA256
        if not source_dirty and not status_is_clean:
            problems.append("source_git_clean_status_inconsistent")
        if source_dirty and status_is_clean:
            problems.append("source_git_dirty_status_inconsistent")

    runtime_image = _traceability_value(manifest, "runtime_image")
    if runtime_image is not _MISSING and runtime_image is not None and (
        not isinstance(runtime_image, str)
        or RUNTIME_IMAGE_PATTERN.fullmatch(runtime_image) is None
    ):
        problems.append("runtime_image_digest_invalid")

    build_receipt = _traceability_value(manifest, "build_receipt_sha256")
    if build_receipt is not _MISSING and build_receipt is not None and not (
        _valid_sha256(build_receipt)
    ):
        problems.append("build_receipt_sha256_invalid")

    for field in ("parameter_files_sha256", "calibration_sha256"):
        value = _traceability_value(manifest, field)
        if value is not _MISSING and value is not None and not (
            _valid_sha256_map(value)
        ):
            problems.append(f"{field}_invalid")

    launch_arguments = _traceability_value(manifest, "launch_arguments")
    if (
        launch_arguments is not _MISSING
        and launch_arguments is not None
        and (not isinstance(launch_arguments, dict) or not launch_arguments)
    ):
        problems.append("launch_arguments_invalid")

    return sorted(problems)


def _declared_storage_files(manifest: dict[str, Any]) -> list[dict[str, Any]] | None:
    value = manifest.get("storage_files")
    if value is None:
        return None
    if not isinstance(value, list):
        return None
    result: list[dict[str, Any]] = []
    for entry in value:
        if not isinstance(entry, dict):
            return None
        name = entry.get("name")
        size = entry.get("size_bytes")
        if (
            not isinstance(name, str)
            or not name
            or isinstance(size, bool)
            or not isinstance(size, int)
            or size < 0
        ):
            return None
        result.append({"name": name, "size_bytes": size})
    return sorted(result, key=lambda entry: entry["name"])


def _session_audit(
    bag_path: Path,
    session_path: Path,
    metadata_sha256: str,
    storage_files: list[dict[str, Any]],
    topic_names: list[str],
) -> tuple[dict[str, Any], dict[str, Any], list[str], list[str]]:
    required_traceability = sorted(TRACEABILITY_FIELDS)
    if not session_path.is_file():
        build_receipt_path = bag_path.parent / f"{bag_path.name}.build.json"
        traceability = {
            "complete": False,
            "missing_fields": required_traceability,
            "present_fields": [],
            "required_fields": required_traceability,
            "source_clean": None,
            "values_valid": False,
            "values": {},
        }
        return (
            {
                "bag_reindexed": None,
                "bag_valid": None,
                "build_receipt_path": str(build_receipt_path.resolve()),
                "build_receipt_present": build_receipt_path.is_file(),
                "build_receipt_schema_supported_for_reproducibility": False,
                "build_receipt_sha256": None,
                "build_receipt_sha256_matches": None,
                "capture_complete": None,
                "integrity_complete": False,
                "forced_termination": None,
                "metadata_sha256_matches": None,
                "output_path_matches": None,
                "path": str(session_path.resolve()),
                "present": False,
                "recorded_topics_cover_metadata": None,
                "recorded_topics_match": None,
                "recorder_exit_code": None,
                "schema_supported_for_reproducibility": False,
                "schema_version": None,
                "sha256": None,
                "storage_files_match": None,
                "terminal_state": None,
            },
            traceability,
            [],
            ["missing_session_manifest"],
        )

    contents = session_path.read_bytes()
    try:
        manifest = json.loads(contents)
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise AuditError("session manifest is not valid JSON") from error
    if not isinstance(manifest, dict):
        raise AuditError("session manifest root must be an object")

    problems: list[str] = []
    traceability_problems: list[str] = []

    def optional_session_bool(field: str) -> bool | None:
        if field not in manifest:
            return None
        value = manifest[field]
        if not isinstance(value, bool):
            problems.append(f"session_{field}_invalid")
            return None
        return value

    def optional_session_int(field: str) -> int | None:
        if field not in manifest:
            return None
        value = manifest[field]
        if isinstance(value, bool) or not isinstance(value, int):
            problems.append(f"session_{field}_invalid")
            return None
        return value

    def optional_session_string(field: str) -> str | None:
        if field not in manifest or manifest[field] is None:
            return None
        value = manifest[field]
        if not isinstance(value, str) or not value.strip():
            problems.append(f"session_{field}_invalid")
            return None
        return value

    bag_valid = optional_session_bool("bag_valid")
    bag_reindexed = optional_session_bool("bag_reindexed")
    forced_termination = optional_session_bool("forced_termination")
    recorder_exit_code = optional_session_int("recorder_exit_code")
    terminal_state = optional_session_string("terminal_state")
    capture_complete: bool | None = None
    if forced_termination is True or (
        recorder_exit_code is not None and recorder_exit_code != 0
    ):
        capture_complete = False
    elif forced_termination is False and recorder_exit_code == 0:
        capture_complete = True
    if bag_valid is False:
        problems.append("session_bag_validation_failed")
    session_schema_version = manifest.get("schema_version")
    schema_supported_for_reproducibility = (
        isinstance(session_schema_version, int)
        and not isinstance(session_schema_version, bool)
        and session_schema_version == 2
    )
    if not schema_supported_for_reproducibility:
        traceability_problems.append("session_schema_version_unsupported")
    build_receipt_path = bag_path.parent / f"{bag_path.name}.build.json"
    build_receipt_present = build_receipt_path.is_file()
    build_receipt_schema_supported_for_reproducibility = (
        BUILD_RECEIPT_SCHEMA_SUPPORTED_FOR_REPRODUCIBILITY
    )
    build_receipt_sha256 = (
        _sha256_file(build_receipt_path) if build_receipt_present else None
    )
    declared_build_receipt_sha256 = manifest.get("build_receipt_sha256")
    if build_receipt_present or declared_build_receipt_sha256 is not None:
        if not build_receipt_schema_supported_for_reproducibility:
            traceability_problems.append(
                "build_receipt_schema_unsupported"
            )
    build_receipt_sha256_matches: bool | None = None
    if declared_build_receipt_sha256 is not None:
        if _valid_sha256(declared_build_receipt_sha256):
            if build_receipt_present:
                build_receipt_sha256_matches = (
                    declared_build_receipt_sha256.lower()
                    == build_receipt_sha256.lower()
                )
                if not build_receipt_sha256_matches:
                    traceability_problems.append(
                        "build_receipt_sha256_mismatch"
                    )
            else:
                build_receipt_sha256_matches = False
                traceability_problems.append("build_receipt_missing")
        else:
            build_receipt_sha256_matches = False
    declared_metadata_sha256 = manifest.get("metadata_sha256")
    metadata_matches: bool | None = None
    if declared_metadata_sha256 is not None:
        metadata_matches = declared_metadata_sha256 == metadata_sha256
        if not metadata_matches:
            problems.append("session_metadata_sha256_mismatch")

    declared_output_path = manifest.get("output_path")
    output_path_matches: bool | None = None
    if isinstance(declared_output_path, str) and declared_output_path:
        output_path_matches = (
            Path(declared_output_path).resolve(strict=False) == bag_path
        )

    actual_storage = [
        {"name": entry["name"], "size_bytes": entry["size_bytes"]}
        for entry in storage_files
    ]
    declared_storage = _declared_storage_files(manifest)
    storage_files_match: bool | None = None
    if "storage_files" in manifest:
        storage_files_match = declared_storage == actual_storage
        if not storage_files_match:
            problems.append("session_storage_files_mismatch")

    recorded_topics = manifest.get("recorded_topics")
    recorded_topics_match: bool | None = None
    recorded_topics_cover_metadata: bool | None = None
    if "recorded_topics" in manifest:
        if not isinstance(recorded_topics, list) or not all(
            isinstance(topic, str) and topic for topic in recorded_topics
        ):
            problems.append("session_recorded_topics_invalid")
        else:
            configured_topics = sorted(set(recorded_topics))
            metadata_topics = sorted(set(topic_names))
            recorded_topics_match = configured_topics == metadata_topics
            recorded_topics_cover_metadata = set(metadata_topics).issubset(
                configured_topics
            )
            if not recorded_topics_cover_metadata:
                problems.append("session_recorded_topics_missing_metadata_topic")

    present_fields = sorted(
        field
        for field in TRACEABILITY_FIELDS
        if _has_traceability_value(manifest, field)
    )
    missing_fields = sorted(set(TRACEABILITY_FIELDS) - set(present_fields))
    traceability_values: dict[str, Any] = {}
    for field in present_fields:
        value = _traceability_value(manifest, field)
        if field == "recorded_topics" and isinstance(value, list):
            value = sorted(set(value))
        traceability_values[field] = value
    source_dirty = _traceability_value(manifest, "source_git.dirty")
    source_clean: bool | None = None
    value_problems = _traceability_value_problems(manifest)
    traceability_problems.extend(value_problems)
    if isinstance(source_dirty, bool):
        source_clean = not source_dirty
        if source_dirty:
            traceability_problems.append("source_git_dirty_without_retained_patch")
    if missing_fields:
        traceability_problems.append("traceability_fields_missing")
    traceability = {
        "complete": not missing_fields,
        "missing_fields": missing_fields,
        "present_fields": present_fields,
        "required_fields": required_traceability,
        "source_clean": source_clean,
        "values_valid": not value_problems and not traceability_problems,
        "values": traceability_values,
    }
    integrity_complete = bool(
        bag_valid is True
        and metadata_matches is True
        and storage_files_match is True
        and recorded_topics_cover_metadata is True
    )
    session = {
        "bag_reindexed": bag_reindexed,
        "bag_valid": bag_valid,
        "build_receipt_path": str(build_receipt_path),
        "build_receipt_present": build_receipt_present,
        "build_receipt_schema_supported_for_reproducibility": (
            build_receipt_schema_supported_for_reproducibility
        ),
        "build_receipt_sha256": build_receipt_sha256,
        "build_receipt_sha256_matches": build_receipt_sha256_matches,
        "capture_complete": capture_complete,
        "integrity_complete": integrity_complete,
        "forced_termination": forced_termination,
        "metadata_sha256_matches": metadata_matches,
        "output_path_matches": output_path_matches,
        "path": str(session_path),
        "present": True,
        "recorded_topics_cover_metadata": recorded_topics_cover_metadata,
        "recorded_topics_match": recorded_topics_match,
        "recorder_exit_code": recorder_exit_code,
        "schema_supported_for_reproducibility": (
            schema_supported_for_reproducibility
        ),
        "schema_version": session_schema_version,
        "sha256": _sha256_bytes(contents),
        "storage_files_match": storage_files_match,
        "terminal_state": terminal_state,
    }
    return session, traceability, problems, sorted(traceability_problems)


def _starting_time_nanoseconds(info: dict[str, Any]) -> int | None:
    starting_time = info.get("starting_time")
    if not isinstance(starting_time, dict):
        return None
    value = starting_time.get("nanoseconds_since_epoch")
    if value is None:
        return None
    return _as_nonnegative_int(value, "starting_time.nanoseconds_since_epoch")


def audit_bag(
    bag_path: Path,
    profile: str,
    session_manifest: Path | None = None,
) -> dict[str, Any]:
    """Return a deterministic, read-only audit of one rosbag2 directory."""
    if profile not in PROFILE_NAMES:
        raise AuditError(f"unknown profile: {profile}")
    bag_path = Path(bag_path).resolve(strict=False)
    if not bag_path.is_dir():
        raise AuditError("bag path is not a directory")

    metadata_path = bag_path / "metadata.yaml"
    info, metadata_contents = _load_metadata(metadata_path)
    metadata_sha256 = _sha256_bytes(metadata_contents)
    duration_ns = _duration_nanoseconds(info)
    duration_seconds = duration_ns / 1_000_000_000
    topics, topics_by_name, integrity_problems = _topic_inventory(
        info, duration_seconds
    )
    if duration_ns == 0 and any(topic["message_count"] for topic in topics):
        integrity_problems.append("nonpositive_duration_with_messages")

    declared_message_count = _as_nonnegative_int(
        info.get("message_count"), "message_count"
    )
    topic_message_count = sum(topic["message_count"] for topic in topics)
    message_count_matches = declared_message_count == topic_message_count
    if not message_count_matches:
        integrity_problems.append("message_count_mismatch")

    storage_files, metadata_storage_paths, storage_problems = _storage_inventory(
        bag_path, info
    )
    integrity_problems.extend(storage_problems)
    bag_sha256 = _canonical_sha256(
        {
            "metadata_sha256": metadata_sha256,
            "storage_files": storage_files,
        }
    )

    if session_manifest is None:
        session_path = bag_path.parent / f"{bag_path.name}.session.json"
    else:
        session_path = Path(session_manifest).resolve(strict=False)
    session, traceability, session_problems, traceability_problems = _session_audit(
        bag_path,
        session_path,
        metadata_sha256,
        storage_files,
        [topic["name"] for topic in topics],
    )
    integrity_problems.extend(session_problems)

    requirements, profile_problems = _evaluate_requirements(
        topics_by_name, profile
    )
    if session["forced_termination"] is True:
        profile_problems.append("capture_forced_termination")
    recorder_exit_code = session["recorder_exit_code"]
    if recorder_exit_code is not None and recorder_exit_code != 0:
        profile_problems.append(
            f"capture_recorder_exit_code:{recorder_exit_code}"
        )
    profile_problems = sorted(set(profile_problems))
    shadow_topics = sorted(
        name for name in topics_by_name if name.startswith(SHADOW_TOPIC_PREFIX)
    )
    valid = not integrity_problems
    suitable = valid and not profile_problems
    reproducible = bool(
        valid
        and session["present"]
        and session["integrity_complete"]
        and session["build_receipt_sha256_matches"] is True
        and session[
            "build_receipt_schema_supported_for_reproducibility"
        ]
        and session["schema_supported_for_reproducibility"]
        and traceability["complete"]
        and traceability["source_clean"] is True
        and traceability["values_valid"]
    )

    return {
        "bag": {
            "duration_nanoseconds": duration_ns,
            "duration_seconds": round(duration_seconds, 9),
            "message_count": declared_message_count,
            "message_count_matches_topic_sum": message_count_matches,
            "metadata_path": str(metadata_path),
            "metadata_sha256": metadata_sha256,
            "metadata_storage_paths": metadata_storage_paths,
            "path": str(bag_path),
            "sha256": bag_sha256,
            "starting_time_nanoseconds": _starting_time_nanoseconds(info),
            "storage_files": storage_files,
            "storage_identifier": info.get("storage_identifier"),
            "topic_message_count": topic_message_count,
        },
        "evidence": {
            "all_candidates": _candidate_evidence(topics_by_name),
            "manual_control": _manual_control_evidence(topics_by_name),
            "planner_shadow": {
                "prefix": SHADOW_TOPIC_PREFIX,
                "required": profile == "shadow-planner",
                "topics": shadow_topics,
            },
        },
        "problems": {
            "integrity": sorted(set(integrity_problems)),
            "profile": profile_problems,
            "traceability": traceability_problems,
        },
        "profile": profile,
        "reproducible": reproducible,
        "requirements": requirements,
        "schema_version": SCHEMA_VERSION,
        "session": session,
        "suitable": suitable,
        "topics": topics,
        "traceability": traceability,
        "valid": valid,
    }


def _error_report(profile: str, error: Exception) -> dict[str, Any]:
    return {
        "error": str(error),
        "profile": profile,
        "reproducible": False,
        "schema_version": SCHEMA_VERSION,
        "suitable": False,
        "valid": False,
    }


def _print_json(report: dict[str, Any]) -> None:
    print(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True))


def main(argv: Iterable[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Read-only rosbag2 flight evidence audit"
    )
    parser.add_argument("bag", type=Path, help="rosbag2 directory")
    parser.add_argument(
        "--profile",
        required=True,
        choices=PROFILE_NAMES,
        help="evidence contract to evaluate",
    )
    parser.add_argument(
        "--session-manifest",
        type=Path,
        help="optional session manifest (defaults to adjacent sidecar)",
    )
    args = parser.parse_args(argv)

    try:
        report = audit_bag(args.bag, args.profile, args.session_manifest)
    except AuditError as error:
        _print_json(_error_report(args.profile, error))
        return 2
    except OSError as error:
        wrapped = AuditError(f"cannot read bag evidence: {error}")
        _print_json(_error_report(args.profile, wrapped))
        return 2
    _print_json(report)
    if not report["valid"]:
        return 2
    if not report["suitable"] or not report["reproducible"]:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
