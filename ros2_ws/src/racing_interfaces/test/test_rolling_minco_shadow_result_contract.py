from pathlib import Path
import re


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MESSAGE_PATH = PACKAGE_ROOT / "msg" / "RollingMincoShadowResult.msg"

EXPECTED_CANDIDATE_STATE = {
    "UNCERTIFIED": 0,
}

EXPECTED_BUILDER_STATUS = {
    "UNCERTIFIED_CANDIDATE_BUILT": 0,
    "INVALID_PREFIX": 1,
    "INVALID_EVENT_TIME_START": 2,
    "INVALID_COURSE_HEADING": 3,
    "INVALID_POLICY": 4,
    "TOTAL_DURATION_LIMIT_EXCEEDED": 5,
    "BACKEND_REQUEST_REJECTED": 6,
    "RESOURCE_LIMIT": 7,
    "MINCO_QUALITY_GATE_REJECTED": 8,
    "NUMERICAL_FINALIZATION_FAILURE": 9,
    "GLOBAL_ASSEMBLY_FAILED": 10,
    "INTERNAL_FAILURE": 11,
}

EXPECTED_PREFIX_STOP_REASON = {
    "CURRENT_LEG_END": 0,
    "CAPACITY_REACHED": 1,
    "FUTURE_EXACT_TRACK_ABSENT": 2,
    "FUTURE_EXACT_TRACK_INELIGIBLE": 3,
    "FUTURE_EXACT_TRACK_UNCERTAIN": 4,
    "FUTURE_SLOT_AMBIGUOUS": 5,
    "CROSS_SLOT_CONFLICT": 6,
    "INTERNAL_PLAN_INVARIANT": 7,
    "FUTURE_EXACT_TRACK_INCOMPATIBLE": 8,
    "FUTURE_SLOT_UNOBSERVED": 9,
    "NOT_AVAILABLE": 255,
}

EXPECTED_GLOBAL_MINCO_STATUS = {
    "UNCERTIFIED_CANDIDATE_BUILT": 0,
    "INVALID_REQUEST": 1,
    "RESOURCE_LIMIT": 2,
    "LEGACY_QUALITY_GATE_REJECTED": 3,
    "NUMERICAL_FINALIZATION_FAILURE": 4,
    "GLOBAL_ASSEMBLY_FAILED": 5,
    "NOT_ATTEMPTED": 255,
}

EXPECTED_MISSING_EVIDENCE = {
    "PASSAGE_GEOMETRY": 1,
    "VERIFIED_CORRIDOR": 2,
    "CONTINUOUS_RANGE_WITNESS": 4,
    "ORDERED_PASSAGE_WITNESS": 8,
    "TERMINAL_STOP_WITNESS": 16,
    "BRAKING_WITNESS": 32,
    "TRACKING_TUBE": 64,
    "CONTROLLER_PROFILE": 128,
    "FRESHNESS_BINDING": 256,
    "START_CAPTURE": 512,
}

EXPECTED_FIELDS = [
    ("bool", "shadow_only"),
    ("bool", "candidate_only"),
    ("uint8", "candidate_state"),
    ("std_msgs/Header", "header"),
    ("uint64", "exact_event_time_token"),
    ("uint64", "tracker_source_instance"),
    ("uint64", "world_frame_epoch"),
    ("uint64", "monotonic_clock_epoch"),
    ("uint64", "batch_revision"),
    ("uint32", "source_frame_index"),
    ("uint8", "prefix_gate_count"),
    ("uint64[3]", "prefix_leg_indices"),
    ("uint64[3]", "prefix_slot_indices"),
    ("uint64[3]", "prefix_course_indices"),
    ("uint64[3]", "prefix_source_track_ids"),
    ("uint64[3]", "prefix_geometry_revisions"),
    ("uint8", "prefix_stop_reason"),
    ("bool", "has_first_blocked_slot"),
    ("uint64", "first_blocked_leg_index"),
    ("uint64", "first_blocked_slot_index"),
    ("uint64", "first_blocked_course_index"),
    ("uint32", "possible_candidate_count"),
    ("uint32", "compatible_candidate_count"),
    ("uint32", "cross_slot_conflict_count"),
    ("uint8", "builder_status"),
    ("string<=160", "global_minco_profile_id"),
    ("uint8", "global_minco_status"),
    ("float64[<=4]", "piece_durations_s"),
    ("geometry_msgs/Point", "terminal_stop_position_m"),
    ("string<=160", "trajectory_representation_profile_id"),
    ("string<=64", "trajectory_content_id_sha256"),
    ("uint64", "solver_elapsed_ns"),
    ("uint32", "missing_evidence_mask"),
]


def _message_contract(text: str):
    constants = {}
    fields = []
    constant_pattern = re.compile(
        r"^(u?int(?:8|16|32|64))\s+([A-Z][A-Z0-9_]*)\s*=\s*(\d+)$"
    )
    field_pattern = re.compile(
        r"^([A-Za-z][A-Za-z0-9_/]*(?:<=\d+)?(?:\[[^]]*\])?)"
        r"\s+([a-z][a-z0-9_]*)$"
    )
    for raw_line in text.splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line:
            continue
        constant_match = constant_pattern.fullmatch(line)
        if constant_match:
            constants[constant_match.group(2)] = int(constant_match.group(3))
            continue
        field_match = field_pattern.fullmatch(line)
        assert field_match is not None, f"unparsed message declaration: {line}"
        fields.append((field_match.group(1), field_match.group(2)))
    return constants, fields


def _prefixed(constants, prefix: str):
    return {
        name.removeprefix(prefix): value
        for name, value in constants.items()
        if name.startswith(prefix)
    }


def test_rolling_minco_result_is_bounded_uncertified_shadow_telemetry():
    text = MESSAGE_PATH.read_text(encoding="utf-8")
    constants, fields = _message_contract(text)

    assert fields == EXPECTED_FIELDS
    assert _prefixed(constants, "CANDIDATE_STATE_") == EXPECTED_CANDIDATE_STATE
    assert (
        _prefixed(constants, "PREFIX_STOP_REASON_")
        == EXPECTED_PREFIX_STOP_REASON
    )
    assert _prefixed(constants, "BUILDER_STATUS_") == EXPECTED_BUILDER_STATUS
    assert (
        _prefixed(constants, "GLOBAL_MINCO_STATUS_")
        == EXPECTED_GLOBAL_MINCO_STATUS
    )
    assert (
        _prefixed(constants, "MISSING_EVIDENCE_")
        == EXPECTED_MISSING_EVIDENCE
    )
    assert len(constants) == (
        len(EXPECTED_CANDIDATE_STATE)
        + len(EXPECTED_PREFIX_STOP_REASON)
        + len(EXPECTED_BUILDER_STATUS)
        + len(EXPECTED_GLOBAL_MINCO_STATUS)
        + len(EXPECTED_MISSING_EVIDENCE)
    )

    field_names = {name for _, name in fields}
    for forbidden_fragment in (
        "execute",
        "execution",
        "adopt",
        "certificate",
        "lease",
        "command",
        "setpoint",
        "control_authority",
        "ready_for_control",
    ):
        assert all(forbidden_fragment not in name for name in field_names)

    lowered = " ".join(text.replace("#", " ").lower().split())
    assert "candidate-only" in lowered
    assert "uncertified" in lowered
    assert "must be true" in lowered
    assert "never grants" in lowered
    assert "unused tail entries must be zero" in lowered
    assert "blocked-slot indices must be zero" in lowered
    assert "one-to-one wire values" in lowered
    assert "prefix_gate_count + 1" in lowered
    assert "zero missing_evidence_mask does not" in lowered
    assert "no controller may consume" in lowered


def test_build_registration_contains_rolling_minco_shadow_result_contract():
    cmake = (PACKAGE_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    assert '"msg/RollingMincoShadowResult.msg"' in cmake
    assert "test_rolling_minco_shadow_result_contract" in cmake

    package_xml = (PACKAGE_ROOT / "package.xml").read_text(encoding="utf-8")
    assert "<test_depend>ament_cmake_pytest</test_depend>" in package_xml
