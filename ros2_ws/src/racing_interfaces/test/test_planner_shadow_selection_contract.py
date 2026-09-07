from pathlib import Path
import re


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MESSAGE_PATH = PACKAGE_ROOT / "msg" / "PlannerShadowSelection.msg"

EXPECTED_STATUS = {
    "TARGET_READY": 0,
    "NEED_MORE_EVIDENCE": 1,
    "AMBIGUOUS": 2,
    "REACQUIRE_PENDING": 3,
    "COURSE_COMPLETE": 4,
    "RESET_REQUIRED": 5,
    "INVALID_INPUT": 6,
}

EXPECTED_REASON = {
    "NONE": 0,
    "TARGET_RESOLVED": 1,
    "CANDIDATE_TRACKS_INSUFFICIENT": 2,
    "PROJECTION_NUMERIC_INVALID": 3,
    "NO_ROBUST_HYPOTHESIS": 4,
    "MULTIPLE_ROBUST_HYPOTHESES": 5,
    "HYPOTHESIS_BUDGET_EXHAUSTED": 6,
    "UNSELECTED_TRACK_CONFLICT": 7,
    "REBIND_NO_CANDIDATE": 8,
    "REBIND_MULTIPLE_CANDIDATES": 9,
    "REBIND_FUTURE_SLOT_CONFLICT": 10,
    "TARGET_LEASE_EXPIRED": 11,
    "COURSE_COMPLETED": 12,
    "INVALID_SNAPSHOT": 13,
    "SNAPSHOT_PROVENANCE_MISMATCH": 14,
    "SNAPSHOT_ROLLBACK": 15,
    "RESET_LATCHED": 16,
    "NUMERIC_ENVIRONMENT_UNSUPPORTED": 17,
    "DUPLICATE_ELIGIBLE_TRACK_ID": 18,
    "CANDIDATE_LIMIT_EXCEEDED": 19,
    "REBIND_ALIAS_BUDGET_EXHAUSTED": 20,
    "INTERNAL_FAILURE": 21,
    "SNAPSHOT_TIME_INVALID": 22,
    "INTERNAL_PLAN_UNAVAILABLE": 23,
    "REBIND_UNCERTAIN_CANDIDATE": 24,
}

EXPECTED_FIELDS = [
    ("bool", "shadow_only"),
    ("std_msgs/Header", "header"),
    ("uint64", "tracker_source_instance"),
    ("uint64", "world_frame_epoch"),
    ("uint64", "monotonic_clock_epoch"),
    ("uint64", "batch_revision"),
    ("uint8", "status"),
    ("uint8", "reason"),
    ("uint32", "eligible_candidate_count"),
    ("uint32", "required_candidate_count"),
    ("uint32", "projected_candidate_count"),
    ("uint32", "evaluated_hypothesis_count"),
    ("uint32", "robust_hypothesis_count"),
    ("uint32", "rebind_possible_candidate_count"),
    ("uint32", "rebind_compatible_candidate_count"),
    ("uint32", "conflict_candidate_count"),
    ("bool", "has_active_target"),
    ("uint64", "active_leg_index"),
    ("uint64", "active_slot_index"),
    ("uint64", "active_course_index"),
    ("uint64", "active_source_track_id"),
    ("bool", "active_target_rebound"),
]


def _message_contract(text: str):
    constants = {}
    fields = []
    constant_pattern = re.compile(
        r"^(u?int(?:8|16|32|64))\s+([A-Z][A-Z0-9_]*)\s*=\s*(\d+)$"
    )
    field_pattern = re.compile(
        r"^([A-Za-z][A-Za-z0-9_/]*(?:\[[^]]*\])?)\s+([a-z][a-z0-9_]*)$"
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


def test_shadow_message_has_exact_bounded_non_authority_shape():
    text = MESSAGE_PATH.read_text(encoding="utf-8")
    constants, fields = _message_contract(text)

    assert fields == EXPECTED_FIELDS
    assert _prefixed(constants, "STATUS_") == EXPECTED_STATUS
    assert _prefixed(constants, "REASON_") == EXPECTED_REASON
    assert len(constants) == len(EXPECTED_STATUS) + len(EXPECTED_REASON)

    lowered_declarations = " ".join(
        f"{type_name} {name}" for type_name, name in fields
    ).lower()
    for forbidden in (
        "geometry_msgs",
        "px4_msgs",
        "trajectory",
        "setpoint",
        "position",
        "velocity",
        "gate_list",
        "future_gate",
    ):
        assert forbidden not in lowered_declarations
    assert "must be true" in text.lower()
    assert "never grants" in text.lower()
    assert "must be zero" in text.lower()
    assert "different publication cadence" in text.lower()
    assert "exactly when status_target_ready" in text.lower()
    assert "reason_target_resolved" in text.lower()
    assert "zero stamp is invalid" in text.lower()
    assert "uint32_max means a saturated lower bound" in text.lower()
    assert "not evaluated" in text.lower()
    assert "capped at 2" in text.lower()


def test_build_registration_contains_shadow_message():
    cmake = (PACKAGE_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    assert '"msg/PlannerShadowSelection.msg"' in cmake
