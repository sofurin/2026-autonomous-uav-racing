from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE_ROOT / "src" / "rolling_minco_shadow_node.cpp"
CONFIG = PACKAGE_ROOT / "config" / "rolling_minco_shadow.yaml"
NUC_CONFIG = (
    PACKAGE_ROOT / "config" / "rolling_minco_shadow_nuc_819312070652.yaml"
)
LAUNCH = PACKAGE_ROOT / "launch" / "rolling_minco_shadow.launch.py"


def _texts() -> tuple[str, str, str]:
    return (
        SOURCE.read_text(encoding="utf-8"),
        CONFIG.read_text(encoding="utf-8"),
        LAUNCH.read_text(encoding="utf-8"),
    )


def test_exact_read_only_topic_contract_and_single_threaded_executor() -> None:
    source, _, launch = _texts()

    assert '"/ov_msckf/odomimu"' in source
    assert '"/perception/gates/detections"' in source
    assert '"/planning/shadow/selection"' in source
    assert '"/planning/shadow/rolling_minco_result"' in source
    assert source.count("create_publisher<") == 3
    assert source.count("create_subscription<") == 4
    assert '"/planning/shadow/preview_scope"' in source
    assert "if (mission_epoch_preview_enabled)" in source
    assert "mission_epoch_preview_enabled: false" in CONFIG.read_text()
    assert "rclcpp::KeepLast(kOdometryHistoryDepth)" in source
    assert "rclcpp::KeepLast(kDetectionHistoryDepth)" in source
    assert "kDetectionHistoryDepth = 1U" in source
    assert "odometry_qos.reliable()" in source
    assert "detections_qos.reliable()" in source
    assert "SingleThreadedExecutor" in source
    assert 'executable="rolling_minco_shadow_node"' in launch


def test_sealed_event_chain_and_fixed_publish_order() -> None:
    source, _, _ = _texts()

    required_chain = (
        "try_make_event_state",
        "try_make_gate_observation_batch",
        "try_make_gate_track_event_snapshot",
        "try_select_gate_track_event",
        "try_make_planner_shadow_selection",
        "try_build_uncertified_rolling_minco_shadow_event",
        "try_make_rolling_minco_shadow_result",
    )
    positions = [source.index(call) for call in required_chain]
    assert positions == sorted(positions)
    assert source.index("selection_publisher_->publish") < source.index(
        "rolling_result_publisher_->publish"
    )
    assert "RollingMincoShadowBuildStatus::InvalidPrefix" not in source
    assert "message.shadow_only" not in source
    assert "message.candidate_only" not in source


def test_no_vehicle_writer_or_command_surface() -> None:
    source, config, launch = _texts()
    combined = "\n".join((source, config, launch))
    forbidden = (
        "px4" + "_msgs",
        "/fmu" + "/in/",
        "Vehicle" + "Command",
        "Trajectory" + "Setpoint",
        "Offboard" + "ControlMode",
    )
    for marker in forbidden:
        assert marker not in combined


def test_nuc_iteration_is_six_gate_incremental_dynamic_geometry() -> None:
    source, _, _ = _texts()
    config = NUC_CONFIG.read_text(encoding="utf-8")

    assert "course.leg_gate_counts: [3, 3]" in config
    assert "course.allow_incremental_leg_acquisition: true" in config
    assert "tracker.maximum_consecutive_full_outliers: 1" in config
    assert "course.sweep_lateral_sign: 0" in config
    assert "initialize_selector(event_state)" in source
    assert "head.translation.position[0U]" in source
    assert "head.translation.position[1U]" in source
    assert "head.yaw.unwrapped_yaw_rad" in source
    for forbidden_geometry_name in (
        "gate_1_position",
        "gate_2_position",
        "gate_3_position",
        "gate_height",
        "expected_gate_shape",
    ):
        assert forbidden_geometry_name not in source


def test_packaged_configuration_is_deliberately_fail_closed() -> None:
    source, config, launch = _texts()

    assert "INVALID_SET_FULL_IMU_FROM_DEPTH_OPTICAL" in config
    assert config.count(".nan") >= 11
    assert "provenance.tracker_source_instance: 0" in config
    assert "provenance.world_frame_epoch: 0" in config
    assert "provenance.monotonic_clock_epoch: 0" in config
    assert "contains_invalid_marker" in source
    assert "full IMU-from-depth-optical extrinsic must be finite" in source
    assert "identity transform" in config
    assert 'LaunchConfiguration("config_path")' in launch
    assert 'DeclareLaunchArgument(\n                "config_path"' in launch


def test_parameters_are_immutable_after_startup_snapshot() -> None:
    source, _, _ = _texts()

    assert "add_on_set_parameters_callback" in source
    assert "result.successful = false" in source
    assert "parameters are startup-only" in source


def test_every_rejection_log_has_event_correlation_fields() -> None:
    source, _, _ = _texts()

    assert "stage=%s reason=%u source_frame_index=%u sec=%d nanosec=%u" in source
    for stage in (
        "openvins_odometry_ingest",
        "openvins_event_state",
        "gate_observation_conversion",
        "gate_track_event",
        "gate_track_selection_event",
        "shadow_selection_adapter",
        "rolling_minco_event_builder",
        "rolling_minco_result_adapter",
    ):
        assert f'"{stage}"' in source


def test_future_camera_event_waits_for_odometry_without_reordering() -> None:
    source, _, _ = _texts()

    assert "kPendingDetectionHardCap" in source
    assert "pending_detections_.push_back" in source
    assert "drain_pending_detections()" in source
    assert "pending_detections_.front()" in source
    assert "OpenVinsEventStateRejectionReason::NoOdometry" in source
    assert "OpenVinsEventStateRejectionReason::ExtrapolationForbidden" in source
    assert source.index("ingest_openvins_odometry(message)") < source.index(
        "drain_pending_detections();"
    )
    assert "pending_detections_.pop_front()" in source
