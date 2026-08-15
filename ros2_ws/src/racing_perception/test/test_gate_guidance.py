import pytest

from racing_perception.gate_guidance import (
    CircularPassageEnvelope,
    PassageEnvelope,
    evaluate_guidance,
)


def test_passage_envelope_reserves_airframe_and_safety_margin() -> None:
    envelope = PassageEnvelope(
        opening_width_m=1.2,
        opening_height_m=0.7,
        airframe_width_m=0.4,
        airframe_height_m=0.4,
        safety_margin_m=0.05,
    )

    assert envelope.is_passable
    assert envelope.safe_half_width_m == pytest.approx(0.35)
    assert envelope.safe_half_height_m == pytest.approx(0.10)


def test_passage_envelope_reports_centering_inside_safe_window() -> None:
    envelope = PassageEnvelope(1.2, 0.7, 0.4, 0.4, 0.05)

    assert envelope.contains_center_error(0.34, -0.09)
    assert not envelope.contains_center_error(0.36, 0.0)
    assert not envelope.contains_center_error(0.0, 0.11)


def test_passage_envelope_rejects_opening_without_reserved_clearance() -> None:
    envelope = PassageEnvelope(0.5, 0.5, 0.4, 0.4, 0.05)

    assert not envelope.is_passable
    assert not envelope.contains_center_error(0.0, 0.0)


def test_guidance_error_accounts_for_body_center_offset_in_camera_frame() -> None:
    envelope = PassageEnvelope(1.2, 0.7, 0.4, 0.4, 0.05)

    guidance = evaluate_guidance(
        gate_center_xyz=(0.12, -0.03, 1.8),
        body_center_xy=(0.02, 0.01),
        envelope=envelope,
    )

    assert guidance.horizontal_error_m == pytest.approx(0.10)
    assert guidance.vertical_error_m == pytest.approx(-0.04)
    assert guidance.forward_distance_m == pytest.approx(1.8)
    assert guidance.centered


def test_guidance_is_not_centered_outside_tight_vertical_window() -> None:
    envelope = PassageEnvelope(1.2, 0.7, 0.4, 0.4, 0.05)

    guidance = evaluate_guidance((0.0, 0.11, 1.0), (0.0, 0.0), envelope)

    assert not guidance.centered


def test_circular_envelope_reserves_clearance_for_airframe_corners() -> None:
    envelope = CircularPassageEnvelope(
        opening_diameter_m=1.2,
        airframe_width_m=0.4,
        airframe_height_m=0.4,
        safety_margin_m=0.05,
    )

    assert envelope.is_passable
    assert envelope.safe_half_width_m == pytest.approx(0.2954356)
    assert envelope.safe_half_height_m == pytest.approx(0.2954356)
    assert envelope.contains_center_error(0.15, 0.15)
    assert not envelope.contains_center_error(0.30, 0.30)


def test_circular_envelope_rejects_opening_smaller_than_airframe_diagonal() -> None:
    envelope = CircularPassageEnvelope(0.6, 0.4, 0.4, 0.05)

    assert not envelope.is_passable
    assert not envelope.contains_center_error(0.0, 0.0)


@pytest.mark.parametrize(
    "values",
    [
        (0.0, 0.7, 0.4, 0.4, 0.05),
        (1.2, 0.7, -0.4, 0.4, 0.05),
        (1.2, 0.7, 0.4, 0.4, -0.01),
    ],
)
def test_passage_envelope_rejects_invalid_dimensions(values) -> None:
    with pytest.raises(ValueError):
        PassageEnvelope(*values)
