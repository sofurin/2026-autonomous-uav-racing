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
