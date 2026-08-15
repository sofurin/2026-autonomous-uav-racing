import numpy as np
import pytest

from racing_perception.circle_gate_geometry import estimate_circle_gate


def _ring_points(
    *, radius_m: float = 0.55, z_m: float = 2.0, count: int = 240
) -> np.ndarray:
    angles = np.linspace(0.0, 2.0 * np.pi, count, endpoint=False)
    return np.column_stack(
        (
            radius_m * np.cos(angles),
            radius_m * np.sin(angles),
            np.full_like(angles, z_m),
        )
    )


def test_estimates_camera_facing_circular_gate() -> None:
    estimate = estimate_circle_gate(_ring_points())

    assert estimate is not None
    np.testing.assert_allclose(estimate.center, np.array([0.0, 0.0, 2.0]), atol=1e-3)
    np.testing.assert_allclose(estimate.normal, np.array([0.0, 0.0, -1.0]), atol=1e-6)
    assert estimate.diameter == pytest.approx(1.10, abs=1e-3)
    assert estimate.frame_score > 0.95


def test_rejects_filled_planar_disc() -> None:
    radii = np.linspace(0.0, 0.55, 20)
    angles = np.linspace(0.0, 2.0 * np.pi, 72, endpoint=False)
    points = np.array(
        [
            (radius * np.cos(angle), radius * np.sin(angle), 2.0)
            for radius in radii
            for angle in angles
        ]
    )

    assert estimate_circle_gate(points) is None


def test_rejects_partial_arc_without_course_level_coverage() -> None:
    angles = np.linspace(0.0, np.pi / 2.0, 100)
    points = np.column_stack(
        (0.55 * np.cos(angles), 0.55 * np.sin(angles), np.full_like(angles, 2.0))
    )

    assert estimate_circle_gate(points) is None
