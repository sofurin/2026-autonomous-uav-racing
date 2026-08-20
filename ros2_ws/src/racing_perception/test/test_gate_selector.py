import pytest

from racing_perception.gate_guidance import (
    CircularPassageEnvelope,
    PassageEnvelope,
)
from racing_perception.gate_observation import (
    CircularOpening,
    GateObservation,
    GateShape,
    RectangularOpening,
)
from racing_perception.gate_selector import (
    GateSelectionConfig,
    GateSelector,
)


def _observation(*, z_m: float, opening, confidence: float) -> GateObservation:
    return GateObservation(
        center_xyz=(0.0, 0.0, z_m),
        normal_xyz=(0.0, 0.0, -1.0),
        opening=opening,
        confidence=confidence,
    )


def test_selects_nearest_passable_gate_without_shape_specific_order() -> None:
    selector = GateSelector(GateSelectionConfig(min_confidence=0.5))
    rectangle = _observation(
        z_m=1.2,
        opening=RectangularOpening(1.2, 0.7),
        confidence=0.70,
    )
    circle = _observation(
        z_m=2.0,
        opening=CircularOpening(1.2),
        confidence=0.95,
    )

    selected = selector.select([circle, rectangle])

    assert selected is not None
    assert selected.observation is rectangle
    assert isinstance(selected.passage_boundary, PassageEnvelope)


def test_rank_preserves_all_passable_candidates_in_nearest_first_order() -> None:
    selector = GateSelector(GateSelectionConfig(min_confidence=0.5))
    near_circle = _observation(
        z_m=1.1,
        opening=CircularOpening(1.2),
        confidence=0.60,
    )
    far_rectangle = _observation(
        z_m=2.0,
        opening=RectangularOpening(1.2, 0.7),
        confidence=0.95,
    )

    ranked = selector.rank([far_rectangle, near_circle])

    assert [candidate.observation for candidate in ranked] == [
        near_circle,
        far_rectangle,
    ]


def test_rank_filters_candidates_to_current_qualification_task_shape() -> None:
    selector = GateSelector(GateSelectionConfig(min_confidence=0.5))
    nearer_rectangle = _observation(
        z_m=1.0,
        opening=RectangularOpening(1.2, 0.7),
        confidence=0.95,
    )
    expected_circle = _observation(
        z_m=1.8,
        opening=CircularOpening(1.2),
        confidence=0.80,
    )

    ranked = selector.rank(
        [nearer_rectangle, expected_circle],
        expected_shape=GateShape.CIRCLE,
    )

    assert [candidate.observation for candidate in ranked] == [
        expected_circle
    ]


def test_after_front_gate_disappears_selector_uses_round_gate_geometry() -> None:
    selector = GateSelector(GateSelectionConfig(min_confidence=0.5))
    circle = _observation(
        z_m=1.3,
        opening=CircularOpening(1.2),
        confidence=0.80,
    )

    selected = selector.select([circle])

    assert selected is not None
    assert selected.observation is circle
    assert isinstance(selected.passage_boundary, CircularPassageEnvelope)
    assert selected.passage_boundary.contains_center_error(0.0, 0.0)


def test_rejects_high_confidence_gate_that_cannot_clear_airframe() -> None:
    selector = GateSelector(
        GateSelectionConfig(
            airframe_width_m=0.4,
            airframe_height_m=0.4,
            safety_margin_m=0.05,
        )
    )
    too_small = _observation(
        z_m=1.0,
        opening=CircularOpening(0.6),
        confidence=0.99,
    )

    assert selector.select([too_small]) is None


@pytest.mark.parametrize("z_m", [-0.1, 0.2, 5.0])
def test_rejects_gate_outside_configured_forward_range(z_m: float) -> None:
    selector = GateSelector(
        GateSelectionConfig(min_forward_distance_m=0.3, max_forward_distance_m=4.0)
    )
    observation = _observation(
        z_m=z_m,
        opening=RectangularOpening(1.2, 0.7),
        confidence=0.9,
    )

    assert selector.select([observation]) is None
