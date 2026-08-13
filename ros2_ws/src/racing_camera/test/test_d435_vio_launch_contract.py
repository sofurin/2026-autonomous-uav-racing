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


def test_launch_owns_the_flight_baseline_imu_bridge() -> None:
    source = (PACKAGE_ROOT / "launch" / "d435_vio.launch.py").read_text(
        encoding="utf-8"
    )
    package = (PACKAGE_ROOT / "package.xml").read_text(encoding="utf-8")

    assert 'package="racing_camera"' in source
    assert 'executable="px4_imu_bridge"' in source
    assert '"input_topic": "fmu/out/sensor_combined"' in source
    assert '"output_topic": "/px4/imu"' in source
    assert '"frame_id": "imu_link"' in source
    assert '"moving_average_samples": 3' in source
    assert "<exec_depend>uav_controller</exec_depend>" not in package

    bridge = (
        PACKAGE_ROOT / "racing_camera" / "px4_imu_bridge_node.py"
    ).read_text(encoding="utf-8")
    assert "output.angular_velocity_covariance[index] = 1.6e-7" in bridge
    assert "output.linear_acceleration_covariance[index] = 4.0e-6" in bridge
