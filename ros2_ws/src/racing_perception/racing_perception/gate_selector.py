"""Shape-agnostic selection of the next visible, passable gate."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Iterable

from .gate_guidance import (
    CircularPassageEnvelope,
    PassageBoundary,
    PassageEnvelope,
)
from .gate_observation import (
    CircularOpening,
    GateObservation,
    GateShape,
    RectangularOpening,
)


@dataclass(frozen=True)
class GateSelectionConfig:
    """Safety and visibility bounds applied before target selection."""

    min_confidence: float = 0.5
    min_forward_distance_m: float = 0.3
    max_forward_distance_m: float = 4.0
    airframe_width_m: float = 0.4
    airframe_height_m: float = 0.4
    safety_margin_m: float = 0.05

    def __post_init__(self) -> None:
        values = (
            self.min_confidence,
            self.min_forward_distance_m,
            self.max_forward_distance_m,
            self.airframe_width_m,
            self.airframe_height_m,
            self.safety_margin_m,
        )
        if not all(isfinite(value) for value in values):
            raise ValueError("selection configuration must be finite")
        if not 0.0 <= self.min_confidence <= 1.0:
            raise ValueError("min_confidence must be between zero and one")
        if self.min_forward_distance_m < 0.0:
            raise ValueError("minimum forward distance cannot be negative")
        if self.max_forward_distance_m <= self.min_forward_distance_m:
            raise ValueError("maximum forward distance must exceed minimum")
        if self.airframe_width_m <= 0.0 or self.airframe_height_m <= 0.0:
            raise ValueError("airframe dimensions must be positive")
        if self.safety_margin_m < 0.0:
            raise ValueError("safety margin cannot be negative")


@dataclass(frozen=True)
class SelectedGate:
    observation: GateObservation
    passage_boundary: PassageBoundary


def passage_boundary_for(
    observation: GateObservation,
    config: GateSelectionConfig,
) -> PassageBoundary:
    """Build the correct clearance model from the observation variant."""
    opening = observation.opening
    if isinstance(opening, RectangularOpening):
        return PassageEnvelope(
            opening_width_m=opening.width_m,
            opening_height_m=opening.height_m,
            airframe_width_m=config.airframe_width_m,
            airframe_height_m=config.airframe_height_m,
            safety_margin_m=config.safety_margin_m,
        )
    if isinstance(opening, CircularOpening):
        return CircularPassageEnvelope(
            opening_diameter_m=opening.diameter_m,
            airframe_width_m=config.airframe_width_m,
            airframe_height_m=config.airframe_height_m,
            safety_margin_m=config.safety_margin_m,
        )
    raise TypeError("unsupported gate-opening variant")


class GateSelector:
    """Choose the nearest safe forward gate, independent of its shape."""

    def __init__(self, config: GateSelectionConfig = GateSelectionConfig()) -> None:
        self._config = config

    def rank(
        self,
        observations: Iterable[GateObservation],
        *,
        expected_shape: GateShape | None = None,
    ) -> list[SelectedGate]:
        """Return every safe candidate in nearest-first selection order."""
        candidates: list[SelectedGate] = []
        for observation in observations:
            if (
                expected_shape is not None
                and observation.shape is not expected_shape
            ):
                continue
            forward_distance_m = observation.center_xyz[2]
            if observation.confidence < self._config.min_confidence:
                continue
            if not (
                self._config.min_forward_distance_m
                <= forward_distance_m
                <= self._config.max_forward_distance_m
            ):
                continue
            passage_boundary = passage_boundary_for(observation, self._config)
            if not passage_boundary.is_passable:
                continue
            candidates.append(
                SelectedGate(
                    observation=observation,
                    passage_boundary=passage_boundary,
                )
            )
        return sorted(
            candidates,
            key=lambda candidate: (
                candidate.observation.center_xyz[2],
                -candidate.observation.confidence,
            ),
        )

    def select(
        self,
        observations: Iterable[GateObservation],
        *,
        expected_shape: GateShape | None = None,
    ) -> SelectedGate | None:
        ranked = self.rank(observations, expected_shape=expected_shape)
        return ranked[0] if ranked else None
