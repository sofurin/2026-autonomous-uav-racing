from pathlib import Path
import re


PACKAGE_ROOT = Path(__file__).parents[1]


def test_color_pointcloud_options_are_explicit_and_default_safe() -> None:
    source = (PACKAGE_ROOT / "launch" / "d435_vio.launch.py").read_text(
        encoding="utf-8"
    )

    expected_defaults = {
        "enable_color": "false",
        "color_profile": "640x480x15",
        "pointcloud_enable": "true",
        "pointcloud_stream_filter": "0",
        "pointcloud_stream_index_filter": "-1",
        "pointcloud_allow_no_texture_points": "false",
        "pointcloud_ordered": "false",
    }
    for name, value in expected_defaults.items():
        declaration = re.compile(
            rf'DeclareLaunchArgument\(\s*"{name}"\s*,\s*'
            rf'default_value="{value}"'
        )
        assert declaration.search(source)

    assert '"rgb_camera.color_profile": LaunchConfiguration(' in source
    assert '"pointcloud.stream_filter": pointcloud_stream_filter' in source
    assert '"pointcloud.stream_index_filter": (' in source
    assert '"pointcloud.allow_no_texture_points": (' in source
    assert '"pointcloud.ordered_pc": pointcloud_ordered' in source
