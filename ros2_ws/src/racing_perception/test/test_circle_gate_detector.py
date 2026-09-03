import numpy as np

from racing_perception.circle_gate_detector import (
    CircleDetectorConfig,
    detect_circle_gates,
    effective_circle_opening_diameter,
    observation_from_circle_detection,
)
from racing_perception.depth_geometry import CameraIntrinsics
from racing_perception.gate_observation import GateShape


def _synthetic_circle_depth(*, filled: bool) -> np.ndarray:
    depth = np.zeros((120, 140), dtype=np.uint16)
    yy, xx = np.indices(depth.shape)
    radius_pixels = np.sqrt((xx - 70) ** 2 + (yy - 60) ** 2)
    mask = radius_pixels <= 30 if filled else np.abs(radius_pixels - 30) <= 2
    depth[mask] = 2000
    return depth


def _config() -> CircleDetectorConfig:
    return CircleDetectorConfig(
        min_depth_m=1.5,
        max_depth_m=2.5,
        cluster_tolerance_m=0.07,
        min_cluster_points=100,
        min_gate_diameter_m=0.8,
        max_gate_diameter_m=1.6,
    )


def test_detects_hollow_circle_from_depth_image() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=70.0, cy=60.0)

    detections = detect_circle_gates(
        _synthetic_circle_depth(filled=False), intrinsics, _config()
    )

    assert len(detections) == 1
    np.testing.assert_allclose(
        detections[0].estimate.center,
        np.array([0.0, 0.0, 2.0]),
        atol=0.03,
    )
    assert abs(detections[0].estimate.diameter - 1.2) < 0.05

    observation = observation_from_circle_detection(
        detections[0], opening_diameter_m=1.0
    )
    assert observation.shape is GateShape.CIRCLE
    assert abs(observation.opening.diameter_m - 1.2) < 0.05


def test_rejects_solid_circle_from_depth_image() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=70.0, cy=60.0)

    assert (
        detect_circle_gates(
            _synthetic_circle_depth(filled=True), intrinsics, _config()
        )
        == []
    )


def test_circle_diameter_adapter_keeps_nominal_fallback_for_invalid_fit() -> None:
    assert (
        effective_circle_opening_diameter(
            nominal_diameter_m=1.0,
            measured_diameter_m=1.8,
            min_diameter_m=0.8,
            max_diameter_m=1.6,
        )
        == 1.0
    )
    assert (
        effective_circle_opening_diameter(
            nominal_diameter_m=1.0,
            measured_diameter_m=float("nan"),
            min_diameter_m=0.8,
            max_diameter_m=1.6,
        )
        == 1.0
    )
