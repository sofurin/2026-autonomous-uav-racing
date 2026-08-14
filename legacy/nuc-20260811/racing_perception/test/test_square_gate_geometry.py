import numpy as np

from racing_perception.square_gate_geometry import estimate_square_gate


def _rectangle_frame_points(width: float, height: float, samples: int = 80) -> np.ndarray:
    horizontal = np.linspace(-width / 2.0, width / 2.0, samples)
    vertical = np.linspace(-height / 2.0, height / 2.0, samples)
    return np.vstack(
        (
            np.column_stack((horizontal, np.full_like(horizontal, height / 2.0))),
            np.column_stack((horizontal, np.full_like(horizontal, -height / 2.0))),
            np.column_stack((np.full_like(vertical, width / 2.0), vertical)),
            np.column_stack((np.full_like(vertical, -width / 2.0), vertical)),
        )
    )


def test_estimates_center_size_and_normal_from_tilted_gate_frame() -> None:
    rng = np.random.default_rng(7)
    frame = _rectangle_frame_points(width=1.20, height=1.00)
    yaw = np.deg2rad(18.0)
    axis_u = np.array([np.cos(yaw), 0.0, -np.sin(yaw)])
    axis_v = np.array([0.0, 1.0, 0.0])
    expected_normal = np.cross(axis_u, axis_v)
    expected_center = np.array([0.15, -0.10, 2.60])
    points = (
        expected_center
        + frame[:, :1] * axis_u
        + frame[:, 1:] * axis_v
        + rng.normal(scale=0.004, size=(frame.shape[0], 1)) * expected_normal
    )

    estimate = estimate_square_gate(points)

    assert estimate is not None
    assert np.linalg.norm(estimate.center - expected_center) < 0.03
    assert abs(estimate.width - 1.20) < 0.05
    assert abs(estimate.height - 1.00) < 0.05
    assert abs(float(estimate.normal @ expected_normal)) > 0.99
    assert estimate.frame_score > 0.80
    assert estimate.plane_rms < 0.01


def test_rejects_filled_planar_surface_without_hollow_center() -> None:
    xs = np.linspace(-0.60, 0.60, 30)
    ys = np.linspace(-0.50, 0.50, 25)
    xx, yy = np.meshgrid(xs, ys)
    points = np.column_stack((xx.ravel(), yy.ravel(), np.full(xx.size, 2.0)))

    assert estimate_square_gate(points) is None


def test_accepts_gate_frame_with_unrelated_points_inside_opening() -> None:
    frame = _rectangle_frame_points(width=1.20, height=1.00)
    xs = np.linspace(-0.55, 0.55, 30)
    ys = np.linspace(-0.45, 0.45, 25)
    xx, yy = np.meshgrid(xs, ys)
    clutter = np.column_stack((xx.ravel(), yy.ravel()))
    planar_points = np.vstack((frame, clutter))
    points = np.column_stack((planar_points, np.full(planar_points.shape[0], 2.0)))

    estimate = estimate_square_gate(points)

    assert estimate is not None
    assert estimate.frame_score > 0.32
