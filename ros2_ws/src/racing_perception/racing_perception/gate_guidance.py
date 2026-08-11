"""Pure geometry helpers for safe square-gate passage guidance."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class PassageEnvelope:
    """Opening clearance available to the airframe center on the gate plane."""

    opening_width_m: float
    opening_height_m: float
    airframe_width_m: float
    airframe_height_m: float
    safety_margin_m: float = 0.0

    def __post_init__(self) -> None:
        dimensions = (
            self.opening_width_m,
            self.opening_height_m,
            self.airframe_width_m,
            self.airframe_height_m,
        )
        if any(value <= 0.0 for value in dimensions):
            raise ValueError("opening and airframe dimensions must be positive")
        if self.safety_margin_m < 0.0:
            raise ValueError("safety margin cannot be negative")

    @property
    def safe_half_width_m(self) -> float:
        return (
            self.opening_width_m - self.airframe_width_m
        ) / 2.0 - self.safety_margin_m

    @property
    def safe_half_height_m(self) -> float:
        return (
            self.opening_height_m - self.airframe_height_m
        ) / 2.0 - self.safety_margin_m

    @property
    def is_passable(self) -> bool:
        return self.safe_half_width_m > 0.0 and self.safe_half_height_m > 0.0

    def contains_center_error(self, horizontal_m: float, vertical_m: float) -> bool:
        """Return whether a body-center error lies inside the safe window."""
        return (
            self.is_passable
            and abs(horizontal_m) <= self.safe_half_width_m
            and abs(vertical_m) <= self.safe_half_height_m
        )


@dataclass(frozen=True)
class GuidanceState:
    """Gate-center error relative to the airframe centerline."""

    horizontal_error_m: float
    vertical_error_m: float
    forward_distance_m: float
    centered: bool


def evaluate_guidance(
    gate_center_xyz: tuple[float, float, float],
    body_center_xy: tuple[float, float],
    envelope: PassageEnvelope,
) -> GuidanceState:
    """Evaluate a camera-optical-frame gate center against the safe window."""
    horizontal_error = float(gate_center_xyz[0] - body_center_xy[0])
    vertical_error = float(gate_center_xyz[1] - body_center_xy[1])
    return GuidanceState(
        horizontal_error_m=horizontal_error,
        vertical_error_m=vertical_error,
        forward_distance_m=float(gate_center_xyz[2]),
        centered=envelope.contains_center_error(horizontal_error, vertical_error),
    )
