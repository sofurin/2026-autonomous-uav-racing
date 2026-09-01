from pathlib import Path
import re


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
MESSAGE_PATH = (
    REPOSITORY_ROOT
    / "ros2_ws"
    / "src"
    / "racing_interfaces"
    / "msg"
    / "PlannerShadowSelection.msg"
)
SELECTOR_HEADER_PATH = (
    REPOSITORY_ROOT
    / "ros2_ws"
    / "src"
    / "racing_planning"
    / "include"
    / "racing_planning"
    / "serpentine_gate_selector.hpp"
)


def _message_constants(text: str, prefix: str) -> dict[str, int]:
    pattern = re.compile(
        rf"^uint8\s+{re.escape(prefix)}([A-Z][A-Z0-9_]*)\s*=\s*(\d+)$",
        flags=re.MULTILINE,
    )
    return {name: int(value) for name, value in pattern.findall(text)}


def _camel_to_upper_snake(name: str) -> str:
    return re.sub(r"(?<!^)(?=[A-Z])", "_", name).upper()


def _cpp_enum_values(text: str, enum_name: str) -> dict[str, int]:
    match = re.search(
        rf"enum\s+class\s+{re.escape(enum_name)}\s*:[^{{]+{{(.*?)}};",
        text,
        flags=re.DOTALL,
    )
    assert match is not None, f"missing enum class {enum_name}"
    body = re.sub(r"//.*", "", match.group(1))
    values: dict[str, int] = {}
    for item in body.split(","):
        declaration = item.strip()
        if not declaration:
            continue
        entry = re.fullmatch(
            r"([A-Za-z][A-Za-z0-9_]*)\s*=\s*(\d+)U?",
            declaration,
        )
        assert entry is not None, f"unparsed {enum_name} entry: {declaration}"
        values[_camel_to_upper_snake(entry.group(1))] = int(entry.group(2))
    return values


def test_shadow_wire_constants_exactly_cover_planning_enums() -> None:
    message = MESSAGE_PATH.read_text(encoding="utf-8")
    selector = SELECTOR_HEADER_PATH.read_text(encoding="utf-8")

    assert _message_constants(message, "STATUS_") == _cpp_enum_values(
        selector,
        "SerpentineSelectionStatus",
    )
    assert _message_constants(message, "REASON_") == _cpp_enum_values(
        selector,
        "SerpentineSelectionReason",
    )
