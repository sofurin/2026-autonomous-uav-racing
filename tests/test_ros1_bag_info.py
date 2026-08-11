from pathlib import Path


def test_ros1_inspector_uses_reader_metadata_without_deserializing() -> None:
    script = Path("scripts/calibration/ros1_bag_info.py").read_text(
        encoding="utf-8"
    )

    assert "from rosbags.rosbag1 import Reader" in script
    assert "reader.connections" in script
    assert "reader.messages" not in script
