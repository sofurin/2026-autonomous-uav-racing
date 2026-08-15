import numpy as np
import pytest

from racing_perception.gate_observation import (
    CircularOpening,
    GateObservation,
    GateShape,
)
from racing_perception.square_gate_detector import (
    GateDetection,
    observation_from_square_detection,
)
from racing_perception.square_gate_geometry import SquareGateEstimate


def test_rectangular_observation_preserves_flight_detector_values() -> None:
    detection = GateDetection(
        estimate=SquareGateEstimate(
            center=np.array([0.12, -0.08, 1.90]),
            normal=np.array([0.0, 0.0, -1.0]),
            width=1.7,
            height=1.0,
            plane_rms=0.02,
            frame_score=0.82,
        ),
        cluster_size=300,
        score=4.2,
        aspect_ratio_log_error=0.03,
    )

    observation = observation_from_square_detection(
        detection,
        opening_width_m=1.2,
        opening_height_m=0.7,
    )

    assert observation.shape is GateShape.RECTANGLE
    assert observation.center_xyz == pytest.approx((0.12, -0.08, 1.90))
    assert observation.normal_xyz == pytest.approx((0.0, 0.0, -1.0))
    assert observation.confidence == pytest.approx(0.82)
    assert observation.opening.width_m == pytest.approx(1.2)
    assert observation.opening.height_m == pytest.approx(0.7)


def test_circular_observation_has_an_explicit_shape_variant() -> None:
    observation = GateObservation(
        center_xyz=(0.0, 0.1, 2.0),
        normal_xyz=(0.0, 0.0, -2.0),
        opening=CircularOpening(diameter_m=1.0),
        confidence=0.75,
    )

    assert observation.shape is GateShape.CIRCLE
    assert observation.normal_xyz == pytest.approx((0.0, 0.0, -1.0))
    assert observation.opening.diameter_m == pytest.approx(1.0)


@pytest.mark.parametrize(
    "center, normal, confidence",
    [
        ((np.nan, 0.0, 1.0), (0.0, 0.0, -1.0), 0.5),
        ((0.0, 0.0, 1.0), (0.0, 0.0, 0.0), 0.5),
        ((0.0, 0.0, 1.0), (0.0, 0.0, -1.0), 1.1),
    ],
)
def test_observation_rejects_invalid_boundary_values(
    center, normal, confidence
) -> None:
    with pytest.raises(ValueError):
        GateObservation(
            center_xyz=center,
            normal_xyz=normal,
            opening=CircularOpening(diameter_m=1.0),
            confidence=confidence,
        )
