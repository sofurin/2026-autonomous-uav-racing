import numpy as np

from racing_perception.depth_geometry import CameraIntrinsics
from racing_perception.square_gate_detector import DetectorConfig, detect_square_gates


def _synthetic_depth(*, filled: bool) -> np.ndarray:
    depth = np.zeros((100, 120), dtype=np.uint16)
    if filled:
        depth[25:76, 30:91] = 2000
    else:
        depth[25:28, 30:91] = 2000
        depth[73:76, 30:91] = 2000
        depth[25:76, 30:33] = 2000
        depth[25:76, 88:91] = 2000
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
