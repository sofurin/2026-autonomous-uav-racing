"""Depth-first square-gate detector assembled from pure geometry stages."""

from __future__ import annotations

from dataclasses import dataclass
from math import exp, log, log1p

import numpy as np

from .depth_geometry import CameraIntrinsics, depth_to_point_cloud
from .euclidean_clustering import euclidean_cluster_indices
from .gate_observation import GateObservation, RectangularOpening
from .square_gate_geometry import SquareGateEstimate, estimate_square_gate


@dataclass(frozen=True)
class DetectorConfig:
    min_depth_m: float = 0.50
    max_depth_m: float = 4.00
    pixel_stride: int = 1
    cluster_tolerance_m: float = 0.08
    min_cluster_points: int = 50
    max_cluster_points: int = 50_000
    min_gate_size_m: float = 0.40
    max_gate_size_m: float = 2.50
    min_frame_score: float = 0.32
    max_plane_rms_m: float = 0.08
    expected_opening_width_m: float = 0.0
    expected_opening_height_m: float = 0.0
    max_aspect_ratio_log_error: float = 0.35
    min_outer_opening_scale: float = 0.0
    min_facing_normal_z: float = 0.50


@dataclass(frozen=True)
class GateDetection:
    estimate: SquareGateEstimate
    cluster_size: int
    score: float
    aspect_ratio_log_error: float


def observation_from_square_detection(
    detection: GateDetection,
    *,
    opening_width_m: float,
    opening_height_m: float,
) -> GateObservation:
    """Adapt the flight-proven detector output to the shared contract."""
    estimate = detection.estimate
    return GateObservation(
        center_xyz=tuple(estimate.center.tolist()),
        normal_xyz=tuple(estimate.normal.tolist()),
        opening=RectangularOpening(
            width_m=opening_width_m,
            height_m=opening_height_m,
        ),
        confidence=max(0.0, min(1.0, estimate.frame_score)),
    )


def gate_matches_prior(
    estimate: SquareGateEstimate,
    config: DetectorConfig,
) -> tuple[bool, float, float]:
    """Check measured geometry against camera-facing and course priors.

    Returns ``(accepted, aspect_ratio_log_error, quality_scale)``.
    """
    if not 0.0 <= config.min_facing_normal_z <= 1.0:
        raise ValueError("min_facing_normal_z must be between zero and one")
    if -float(estimate.normal[2]) < config.min_facing_normal_z:
        return False, 0.0, 0.0

    expected_width = config.expected_opening_width_m
    expected_height = config.expected_opening_height_m
    if expected_width <= 0.0 and expected_height <= 0.0:
        return True, 0.0, 1.0
    if expected_width <= 0.0 or expected_height <= 0.0:
        raise ValueError("expected opening width and height must both be positive")
    if config.max_aspect_ratio_log_error <= 0.0:
        raise ValueError("max aspect-ratio error must be positive")
    if config.min_outer_opening_scale < 0.0:
        raise ValueError("min_outer_opening_scale cannot be negative")

    expected_large = max(expected_width, expected_height)
    expected_small = min(expected_width, expected_height)
    if config.min_outer_opening_scale > 0.0:
        if estimate.width < expected_large * config.min_outer_opening_scale:
            return False, 0.0, 0.0
        if estimate.height < expected_small * config.min_outer_opening_scale:
            return False, 0.0, 0.0

    expected_ratio = expected_large / expected_small
    measured_ratio = estimate.width / estimate.height
    aspect_error = abs(log(measured_ratio / expected_ratio))
    if aspect_error > config.max_aspect_ratio_log_error:
        return False, aspect_error, 0.0
    quality = exp(-aspect_error / config.max_aspect_ratio_log_error)
    return True, aspect_error, quality


def detect_square_gates(
    depth_mm: np.ndarray,
    intrinsics: CameraIntrinsics,
    config: DetectorConfig = DetectorConfig(),
) -> list[GateDetection]:
    """Detect hollow, approximately square planar clusters in a depth image."""
    points, _ = depth_to_point_cloud(
        depth_mm,
        intrinsics,
        min_depth_m=config.min_depth_m,
        max_depth_m=config.max_depth_m,
        pixel_stride=config.pixel_stride,
    )
    clusters = euclidean_cluster_indices(
        points,
        tolerance=config.cluster_tolerance_m,
        min_points=config.min_cluster_points,
        max_points=config.max_cluster_points,
    )

    detections: list[GateDetection] = []
    for cluster in clusters:
        estimate = estimate_square_gate(
            points[cluster],
            min_size=config.min_gate_size_m,
            max_size=config.max_gate_size_m,
            min_frame_score=config.min_frame_score,
            max_plane_rms=config.max_plane_rms_m,
        )
        if estimate is None:
            continue
        accepted, aspect_ratio_log_error, prior_quality = gate_matches_prior(
            estimate,
            config,
        )
        if not accepted:
            continue
        score = (
            estimate.frame_score
            * log1p(cluster.size)
            / (1.0 + 10.0 * estimate.plane_rms)
        )
        score *= prior_quality
        detections.append(
            GateDetection(
                estimate=estimate,
                cluster_size=int(cluster.size),
                score=float(score),
                aspect_ratio_log_error=float(aspect_ratio_log_error),
            )
        )

    detections.sort(key=lambda detection: detection.score, reverse=True)
    return detections
