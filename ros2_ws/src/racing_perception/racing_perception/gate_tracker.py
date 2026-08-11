"""Small temporal filter for square-gate center detections."""

from __future__ import annotations

from dataclasses import dataclass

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
