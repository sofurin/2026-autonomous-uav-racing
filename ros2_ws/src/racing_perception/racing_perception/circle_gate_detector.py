"""Depth-first circular-gate detector assembled from pure geometry stages."""

from __future__ import annotations

from dataclasses import dataclass
from math import log1p

import numpy as np

from .circle_gate_geometry import CircleGateEstimate, estimate_circle_gate
from .depth_geometry import CameraIntrinsics, depth_to_point_cloud
from .euclidean_clustering import euclidean_cluster_indices
from .gate_observation import CircularOpening, GateObservation


@dataclass(frozen=True)
class CircleDetectorConfig:
    min_depth_m: float = 0.50
    max_depth_m: float = 4.00
    pixel_stride: int = 1
    cluster_tolerance_m: float = 0.08
    min_cluster_points: int = 50
    max_cluster_points: int = 50_000
    min_gate_diameter_m: float = 0.40
    max_gate_diameter_m: float = 2.50
    max_plane_rms_m: float = 0.08
    max_radial_rms_m: float = 0.05
    min_frame_score: float = 0.65
    min_angular_coverage: float = 0.55
    min_facing_normal_z: float = 0.50


@dataclass(frozen=True)
class CircleGateDetection:
    estimate: CircleGateEstimate
    cluster_size: int
    score: float


def effective_circle_opening_diameter(
    *,
    nominal_diameter_m: float,
    measured_diameter_m: float,
    min_diameter_m: float | None = None,
    max_diameter_m: float | None = None,
) -> float:
    """Use a fitted diameter only when it passes the detector bounds.

    The nominal value remains the safe fallback for malformed or ambiguous
    estimates, preserving the prior conservative behavior of the adapter.
    """
    measured_valid = np.isfinite(measured_diameter_m) and measured_diameter_m > 0.0
    if min_diameter_m is not None:
        measured_valid = measured_valid and measured_diameter_m >= min_diameter_m
    if max_diameter_m is not None:
        measured_valid = measured_valid and measured_diameter_m <= max_diameter_m
    return float(measured_diameter_m if measured_valid else nominal_diameter_m)


def observation_from_circle_detection(
    detection: CircleGateDetection,
    *,
    opening_diameter_m: float,
    min_opening_diameter_m: float | None = None,
    max_opening_diameter_m: float | None = None,
) -> GateObservation:
    """Adapt circle-detector output to the shared observation contract."""
    estimate = detection.estimate
    effective_diameter_m = effective_circle_opening_diameter(
        nominal_diameter_m=opening_diameter_m,
        measured_diameter_m=float(estimate.diameter),
        min_diameter_m=min_opening_diameter_m,
        max_diameter_m=max_opening_diameter_m,
    )
    return GateObservation(
        center_xyz=tuple(estimate.center.tolist()),
        normal_xyz=tuple(estimate.normal.tolist()),
        opening=CircularOpening(diameter_m=effective_diameter_m),
        confidence=max(0.0, min(1.0, estimate.frame_score)),
    )


def detect_circle_gates(
    depth_mm: np.ndarray,
    intrinsics: CameraIntrinsics,
    config: CircleDetectorConfig = CircleDetectorConfig(),
) -> list[CircleGateDetection]:
    """Detect hollow, camera-facing circular clusters in a depth image."""
    if not 0.0 <= config.min_facing_normal_z <= 1.0:
        raise ValueError("min_facing_normal_z must be between zero and one")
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

    detections: list[CircleGateDetection] = []
    for cluster in clusters:
        estimate = estimate_circle_gate(
            points[cluster],
            min_diameter=config.min_gate_diameter_m,
            max_diameter=config.max_gate_diameter_m,
            max_plane_rms=config.max_plane_rms_m,
            max_radial_rms=config.max_radial_rms_m,
            min_frame_score=config.min_frame_score,
            min_angular_coverage=config.min_angular_coverage,
        )
        if estimate is None:
            continue
        if -float(estimate.normal[2]) < config.min_facing_normal_z:
            continue
        score = (
            estimate.frame_score
            * estimate.angular_coverage
            * log1p(cluster.size)
            / (1.0 + 10.0 * estimate.plane_rms + 10.0 * estimate.radial_rms)
        )
        detections.append(
            CircleGateDetection(
                estimate=estimate,
                cluster_size=int(cluster.size),
                score=float(score),
            )
        )

    detections.sort(key=lambda detection: detection.score, reverse=True)
    return detections
