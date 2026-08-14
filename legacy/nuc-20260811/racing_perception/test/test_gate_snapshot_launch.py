from pathlib import Path


PACKAGE_ROOT = Path(__file__).parents[1]


def test_square_gate_launch_starts_optional_snapshot_node() -> None:
    source = (PACKAGE_ROOT / "launch" / "square_gate.launch.py").read_text(
        encoding="utf-8"
    )
    setup_source = (PACKAGE_ROOT / "setup.py").read_text(encoding="utf-8")

    assert (
        'DeclareLaunchArgument("enable_snapshot", default_value="true")'
        in source
    )
    assert 'executable="gate_snapshot"' in source
    assert "racing_perception.gate_snapshot_node:main" in setup_source
