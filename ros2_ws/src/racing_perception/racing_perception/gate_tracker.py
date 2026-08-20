"""Small temporal filter for square-gate center detections."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

import numpy as np


@dataclass(frozen=True)
class TrackerConfig:
    smoothing_alpha: float = 0.35
    max_center_jump_m: float = 0.45
    min_confirmations: int = 3
    timeout_s: float = 0.7

    def __post_init__(self) -> None:
        if not 0.0 < self.smoothing_alpha <= 1.0:
            raise ValueError("smoothing_alpha must be in (0, 1]")
        if self.max_center_jump_m <= 0.0:
            raise ValueError("max_center_jump_m must be positive")
        if self.min_confirmations <= 0:
            raise ValueError("min_confirmations must be positive")
        if self.timeout_s <= 0.0:
            raise ValueError("timeout_s must be positive")


@dataclass(frozen=True)
class TrackState:
    center: np.ndarray
    confirmations: int
    confirmed: bool


@dataclass(frozen=True)
class TargetLockConfig:
    max_horizontal_jump_m: float = 0.35
    max_vertical_jump_m: float = 0.75
    max_depth_jump_m: float = 0.35

    def __post_init__(self) -> None:
        if self.max_horizontal_jump_m <= 0.0:
            raise ValueError("max_horizontal_jump_m must be positive")
        if self.max_vertical_jump_m <= 0.0:
            raise ValueError("max_vertical_jump_m must be positive")
        if self.max_depth_jump_m <= 0.0:
            raise ValueError("max_depth_jump_m must be positive")


class GateTargetLock:
    """Keep a confirmed square target from hopping to scene distractors."""

    def __init__(self, config: TargetLockConfig = TargetLockConfig()) -> None:
        self._config = config
        self._reference_center: np.ndarray | None = None
        self._locked = False

    @property
    def locked(self) -> bool:
        return self._locked

    def reset(self) -> None:
        """Release the completed target before acquiring the next gate."""
        self._reference_center = None
        self._locked = False

    def select_index(self, centers: Sequence[np.ndarray]) -> int | None:
        observations = [self._validated_center(center) for center in centers]
        if not observations:
            return None
        if self._reference_center is None:
            return 0

        reference = self._reference_center
        admissible: list[tuple[float, int]] = []
        for index, observation in enumerate(observations):
            delta = np.abs(observation - reference)
            if (
                delta[0] <= self._config.max_horizontal_jump_m
                and delta[1] <= self._config.max_vertical_jump_m
                and delta[2] <= self._config.max_depth_jump_m
            ):
                normalized_distance = (
                    (delta[0] / self._config.max_horizontal_jump_m) ** 2
                    + (delta[1] / self._config.max_vertical_jump_m) ** 2
                    + (delta[2] / self._config.max_depth_jump_m) ** 2
                )
                admissible.append((float(normalized_distance), index))
        if admissible:
            return min(admissible)[1]
        return None if self._locked else 0

    def observe(self, center: np.ndarray, *, confirmed: bool) -> None:
        self._reference_center = self._validated_center(center).copy()
        self._locked = self._locked or bool(confirmed)

    @staticmethod
    def _validated_center(center: np.ndarray) -> np.ndarray:
        observation = np.asarray(center, dtype=float)
        if observation.shape != (3,) or not np.all(np.isfinite(observation)):
            raise ValueError("center must contain three finite coordinates")
        return observation


class GateCenterTracker:
    """EMA center tracker with jump rejection and short-dropout continuity."""

    def __init__(self, config: TrackerConfig = TrackerConfig()) -> None:
        self._config = config
        self._center: np.ndarray | None = None
        self._confirmations = 0
        self._last_observation_s: float | None = None

    def update(self, center: np.ndarray, stamp_s: float) -> TrackState:
        observation = np.asarray(center, dtype=float)
        if observation.shape != (3,) or not np.all(np.isfinite(observation)):
            raise ValueError("center must contain three finite coordinates")
        if self._last_observation_s is not None and stamp_s < self._last_observation_s:
            raise ValueError("observation timestamps cannot move backwards")

        expired = (
            self._last_observation_s is not None
            and stamp_s - self._last_observation_s > self._config.timeout_s
        )
        jumped = (
            self._center is not None
            and np.linalg.norm(observation - self._center)
            > self._config.max_center_jump_m
        )
        if self._center is None or expired or jumped:
            self._center = observation.copy()
            self._confirmations = 1
        else:
            alpha = self._config.smoothing_alpha
            self._center = alpha * observation + (1.0 - alpha) * self._center
            self._confirmations += 1
        self._last_observation_s = float(stamp_s)
        return self._state()

    def reset(self) -> None:
        """Forget the retired target before acquiring the next task target."""
        self._center = None
        self._confirmations = 0
        self._last_observation_s = None

    def miss(self, stamp_s: float) -> None:
        if self._last_observation_s is None:
            return
        if stamp_s < self._last_observation_s:
            raise ValueError("observation timestamps cannot move backwards")
        if stamp_s - self._last_observation_s > self._config.timeout_s:
            self._center = None
            self._confirmations = 0
            self._last_observation_s = None

    def _state(self) -> TrackState:
        if self._center is None:
            raise RuntimeError("tracker has no active observation")
        return TrackState(
            center=self._center.copy(),
            confirmations=self._confirmations,
            confirmed=self._confirmations >= self._config.min_confirmations,
        )
