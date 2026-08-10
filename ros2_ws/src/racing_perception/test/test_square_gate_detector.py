import numpy as np

from racing_perception.depth_geometry import CameraIntrinsics
from racing_perception.square_gate_detector import (
    DetectorConfig,
    detect_square_gates,
    gate_matches_prior,
)
from racing_perception.square_gate_geometry import SquareGateEstimate


def _synthetic_depth(
    *,
    filled: bool,
    width_pixels: int = 61,
    height_pixels: int = 51,
) -> np.ndarray:
    depth = np.zeros((100, 120), dtype=np.uint16)
    x_min = (depth.shape[1] - width_pixels) // 2
    x_max = x_min + width_pixels
    y_min = (depth.shape[0] - height_pixels) // 2
    y_max = y_min + height_pixels
    if filled:
        depth[y_min:y_max, x_min:x_max] = 2000
    else:
        depth[y_min : y_min + 3, x_min:x_max] = 2000
        depth[y_max - 3 : y_max, x_min:x_max] = 2000
        depth[y_min:y_max, x_min : x_min + 3] = 2000
        depth[y_min:y_max, x_max - 3 : x_max] = 2000
    return depth


def test_detects_hollow_gate_from_depth_image() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=60.0, cy=50.0)
    config = DetectorConfig(
        min_depth_m=1.5,
        max_depth_m=2.5,
        cluster_tolerance_m=0.05,
        min_cluster_points=50,
        min_gate_size_m=0.5,
        max_gate_size_m=2.0,
    )

    detections = detect_square_gates(_synthetic_depth(filled=False), intrinsics, config)

    assert len(detections) == 1
    estimate = detections[0].estimate
    np.testing.assert_allclose(estimate.center, np.array([0.0, 0.0, 2.0]), atol=0.03)
    assert abs(estimate.width - 1.20) < 0.05
    assert abs(estimate.height - 1.00) < 0.05


def test_rejects_solid_depth_patch() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=60.0, cy=50.0)
    config = DetectorConfig(
        min_depth_m=1.5,
        max_depth_m=2.5,
        cluster_tolerance_m=0.05,
        min_cluster_points=50,
        min_gate_size_m=0.5,
        max_gate_size_m=2.0,
    )

    assert detect_square_gates(_synthetic_depth(filled=True), intrinsics, config) == []


def test_expected_opening_ratio_accepts_scaled_outer_frame() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=60.0, cy=50.0)
    config = DetectorConfig(
        min_depth_m=1.5,
        max_depth_m=2.5,
        cluster_tolerance_m=0.05,
        min_cluster_points=50,
        min_gate_size_m=0.5,
        max_gate_size_m=2.5,
        expected_opening_width_m=1.2,
        expected_opening_height_m=0.7,
        max_aspect_ratio_log_error=0.10,
    )

    detections = detect_square_gates(
        _synthetic_depth(filled=False, width_pixels=86, height_pixels=51),
        intrinsics,
        config,
    )

    assert len(detections) == 1
    assert detections[0].aspect_ratio_log_error < 0.10


def test_expected_opening_ratio_rejects_wrong_shape() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=60.0, cy=50.0)
    config = DetectorConfig(
        min_depth_m=1.5,
        max_depth_m=2.5,
        cluster_tolerance_m=0.05,
        min_cluster_points=50,
        min_gate_size_m=0.5,
        max_gate_size_m=2.5,
        expected_opening_width_m=1.2,
        expected_opening_height_m=0.7,
        max_aspect_ratio_log_error=0.10,
    )

    detections = detect_square_gates(
        _synthetic_depth(filled=False, width_pixels=61, height_pixels=51),
        intrinsics,
        config,
    )

    assert detections == []


def test_expected_opening_rejects_partial_frame_smaller_than_clearance() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=60.0, cy=50.0)
    config = DetectorConfig(
        min_depth_m=1.5,
        max_depth_m=2.5,
        cluster_tolerance_m=0.05,
        min_cluster_points=25,
        min_gate_size_m=0.3,
        max_gate_size_m=2.5,
        expected_opening_width_m=1.2,
        expected_opening_height_m=0.7,
        max_aspect_ratio_log_error=0.10,
        min_outer_opening_scale=0.95,
    )

    detections = detect_square_gates(
        _synthetic_depth(filled=False, width_pixels=43, height_pixels=25),
        intrinsics,
        config,
    )

    assert detections == []


def test_gate_prior_rejects_surface_not_facing_camera() -> None:
    estimate = SquareGateEstimate(
        center=np.array([0.0, 0.0, 1.0]),
        normal=np.array([0.0, -1.0, 0.0]),
        width=1.7,
        height=1.0,
        plane_rms=0.01,
        frame_score=0.8,
    )
    config = DetectorConfig(
        expected_opening_width_m=1.2,
        expected_opening_height_m=0.7,
        min_facing_normal_z=0.5,
    )

    accepted, _, _ = gate_matches_prior(estimate, config)

    assert not accepted


def test_zero_outer_scale_treats_approximate_size_as_soft_prior() -> None:
    estimate = SquareGateEstimate(
        center=np.array([0.0, 0.0, 1.0]),
        normal=np.array([0.0, 0.0, -1.0]),
        width=1.0,
        height=0.6,
        plane_rms=0.01,
        frame_score=0.8,
    )
    config = DetectorConfig(
        expected_opening_width_m=1.2,
        expected_opening_height_m=0.7,
        max_aspect_ratio_log_error=0.35,
        min_outer_opening_scale=0.0,
    )

    accepted, _, quality = gate_matches_prior(estimate, config)

    assert accepted
    assert 0.0 < quality <= 1.0
