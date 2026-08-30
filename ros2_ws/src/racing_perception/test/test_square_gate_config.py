from pathlib import Path

import pytest
import yaml


def test_live_config_preserves_flight_bag_gate_calibration() -> None:
    config_path = Path(__file__).parents[1] / "config" / "square_gate.yaml"
    parameters = yaml.safe_load(config_path.read_text(encoding="utf-8"))[
        "square_gate_detector"
    ]["ros__parameters"]

    assert parameters["enable_circle_detection"] is False
    assert parameters["circle_max_radial_rms_m"] == pytest.approx(0.15)
    assert parameters["circle_min_frame_score"] == pytest.approx(0.25)
    assert parameters["circle_min_angular_coverage"] == pytest.approx(0.50)
    assert parameters["cross_shape_alias_horizontal_m"] == pytest.approx(0.25)
    assert parameters["cross_shape_alias_vertical_m"] == pytest.approx(0.25)
    assert parameters["cross_shape_alias_depth_m"] == pytest.approx(0.25)
    assert parameters["cluster_tolerance_m"] == pytest.approx(0.08)
    assert parameters["pixel_stride"] == 6
    assert parameters["locked_pixel_stride"] == 4
    assert parameters["lookahead_detection_divisor"] == 2
    # Flight gate_alignment_20260811_175538: once the correct square was
    # locked, dense ROI samples measured up to 0.127 m plane RMS and 0.40
    # aspect error as the fabric and rear ring shared a depth cluster.
    assert parameters["locked_cluster_tolerance_m"] == pytest.approx(0.10)
    assert parameters["locked_max_plane_rms_m"] == pytest.approx(0.14)
    assert parameters["locked_max_aspect_ratio_log_error"] == pytest.approx(0.42)
    assert parameters["locked_roi_x_min_fraction"] == pytest.approx(0.15)
    assert parameters["locked_roi_x_max_fraction"] == pytest.approx(0.85)
    assert parameters["locked_roi_y_min_fraction"] == pytest.approx(0.0)
    assert parameters["locked_roi_y_max_fraction"] == pytest.approx(0.90)
    assert parameters["min_frame_score"] == pytest.approx(0.18)
    assert parameters["min_partial_frame_post_length_m"] == pytest.approx(0.20)
    assert parameters["min_partial_frame_crossbar_coverage"] == pytest.approx(0.60)
    assert parameters["max_aspect_ratio_log_error"] == pytest.approx(0.25)
    # Flight gate_alignment_20260811_170507: the intended front frame was
    # consistently at least 1.42 x 0.85 m.  Smaller accepted structures came
    # from the rear ring and its supports, so they must not enter tracking.
    assert parameters["min_outer_opening_scale"] == pytest.approx(1.10)
    assert parameters["target_lock_max_horizontal_jump_m"] == pytest.approx(0.35)
    assert parameters["target_lock_max_vertical_jump_m"] == pytest.approx(0.75)
    assert parameters["target_lock_max_depth_jump_m"] == pytest.approx(0.35)
    assert parameters["target_lock_min_initial_quality"] == pytest.approx(0.18)
    assert parameters["target_lock_allow_partial_targets"] is False
    assert parameters["min_guidance_confidence"] == pytest.approx(0.30)
