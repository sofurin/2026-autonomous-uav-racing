"""Shape-aware gate observations shared by perception and guidance."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from math import isfinite, sqrt


class GateShape(str, Enum):
    """Geometry variant for a detected gate opening."""

    RECTANGLE = "rectangle"
    CIRCLE = "circle"


@dataclass(frozen=True)
class RectangularOpening:
    """Clear rectangular opening dimensions on the gate plane."""

    width_m: float
    height_m: float

    def __post_init__(self) -> None:
        if not isfinite(self.width_m) or self.width_m <= 0.0:
            raise ValueError("opening width must be finite and positive")
        if not isfinite(self.height_m) or self.height_m <= 0.0:
            raise ValueError("opening height must be finite and positive")

    @property
    def shape(self) -> GateShape:
        return GateShape.RECTANGLE


@dataclass(frozen=True)
class CircularOpening:
    """Clear circular opening diameter on the gate plane."""

    diameter_m: float

    def __post_init__(self) -> None:
        if not isfinite(self.diameter_m) or self.diameter_m <= 0.0:
            raise ValueError("opening diameter must be finite and positive")

    @property
    def shape(self) -> GateShape:
        return GateShape.CIRCLE


GateOpening = RectangularOpening | CircularOpening


def _finite_vector3(values, field_name: str) -> tuple[float, float, float]:
    vector = tuple(float(value) for value in values)
    if len(vector) != 3 or not all(isfinite(value) for value in vector):
        raise ValueError(f"{field_name} must contain three finite values")
    return vector


@dataclass(frozen=True)
class GateObservation:
    """Validated, detector-independent observation in a camera frame."""

    center_xyz: tuple[float, float, float]
    normal_xyz: tuple[float, float, float]
    opening: GateOpening
    confidence: float

    def __post_init__(self) -> None:
        center = _finite_vector3(self.center_xyz, "center_xyz")
        normal = _finite_vector3(self.normal_xyz, "normal_xyz")
        normal_length = sqrt(sum(component * component for component in normal))
        if normal_length <= 1e-9:
            raise ValueError("normal_xyz must be non-zero")
        if not isinstance(self.opening, (RectangularOpening, CircularOpening)):
            raise ValueError("opening must be a supported gate-opening variant")
        confidence = float(self.confidence)
        if not isfinite(confidence) or not 0.0 <= confidence <= 1.0:
            raise ValueError("confidence must be finite and between zero and one")

        object.__setattr__(self, "center_xyz", center)
        object.__setattr__(
            self,
            "normal_xyz",
            tuple(component / normal_length for component in normal),
        )
        object.__setattr__(self, "confidence", confidence)

    @property
    def shape(self) -> GateShape:
        return self.opening.shape
