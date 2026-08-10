"""Depth-first square-gate detector assembled from pure geometry stages."""

from __future__ import annotations

from dataclasses import dataclass
from math import exp, log, log1p

import numpy as np

from .depth_geometry import CameraIntrinsics, depth_to_point_cloud
from .euclidean_clustering import euclidean_cluster_indices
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
    max_aspect_ratio_log_error: float = 0.20


@dataclass(frozen=True)
class GateDetection:
    estimate: SquareGateEstimate
    cluster_size: int
    score: float
    aspect_ratio_log_error: float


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
    expected_ratio: float | None = None
    if config.expected_opening_width_m > 0.0 or config.expected_opening_height_m > 0.0:
        if config.expected_opening_width_m <= 0.0 or config.expected_opening_height_m <= 0.0:
            raise ValueError("expected opening width and height must both be positive")
        if config.max_aspect_ratio_log_error <= 0.0:
            raise ValueError("max aspect-ratio error must be positive")
        expected_ratio = max(
            config.expected_opening_width_m,
            config.expected_opening_height_m,
        ) / min(
            config.expected_opening_width_m,
            config.expected_opening_height_m,
        )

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
        aspect_ratio_log_error = 0.0
        if expected_ratio is not None:
            measured_ratio = estimate.width / estimate.height
            aspect_ratio_log_error = abs(log(measured_ratio / expected_ratio))
            if aspect_ratio_log_error > config.max_aspect_ratio_log_error:
                continue
        score = (
            estimate.frame_score
            * log1p(cluster.size)
            / (1.0 + 10.0 * estimate.plane_rms)
        )
        if expected_ratio is not None:
            score *= exp(
                -aspect_ratio_log_error / config.max_aspect_ratio_log_error
            )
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
