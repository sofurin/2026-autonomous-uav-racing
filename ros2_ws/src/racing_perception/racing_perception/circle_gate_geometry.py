"""Geometry checks for a hollow circular gate point cluster."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class CircleGateEstimate:
    center: np.ndarray
    normal: np.ndarray
    diameter: float
    plane_rms: float
    radial_rms: float
    frame_score: float
    angular_coverage: float


def estimate_circle_gate(
    points: np.ndarray,
    *,
    min_diameter: float = 0.40,
    max_diameter: float = 5.00,
    max_plane_rms: float = 0.08,
    max_radial_rms: float = 0.05,
    min_frame_score: float = 0.65,
    min_angular_coverage: float = 0.55,
) -> CircleGateEstimate | None:
    """Fit a planar ring and reject filled discs and incomplete arcs."""
    cloud = np.asarray(points, dtype=np.float64)
    if cloud.ndim != 2 or cloud.shape[1] != 3:
        raise ValueError("points must have shape (N, 3)")
    if min_diameter <= 0.0 or max_diameter <= min_diameter:
        raise ValueError("diameter limits must be positive and increasing")
    if max_plane_rms <= 0.0 or max_radial_rms <= 0.0:
        raise ValueError("fit-error limits must be positive")
    if not 0.0 <= min_frame_score <= 1.0:
        raise ValueError("min_frame_score must be between zero and one")
    if not 0.0 <= min_angular_coverage <= 1.0:
        raise ValueError("min_angular_coverage must be between zero and one")

    cloud = cloud[np.all(np.isfinite(cloud), axis=1)]
    if cloud.shape[0] < 20:
        return None

    mean = np.mean(cloud, axis=0)
    centered = cloud - mean
    covariance = centered.T @ centered / cloud.shape[0]
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    plane_rms = float(np.sqrt(max(0.0, eigenvalues[0])))
    if plane_rms > max_plane_rms:
        return None

    basis_u = eigenvectors[:, 2]
    basis_v = eigenvectors[:, 1]
    projected = np.column_stack((centered @ basis_u, centered @ basis_v))
    x = projected[:, 0]
    y = projected[:, 1]
    design = np.column_stack((2.0 * x, 2.0 * y, np.ones_like(x)))
    circle_x, circle_y, radius_term = np.linalg.lstsq(
        design,
        x * x + y * y,
        rcond=None,
    )[0]
    radius_squared = radius_term + circle_x * circle_x + circle_y * circle_y
    if radius_squared <= 0.0:
        return None
    radius = float(np.sqrt(radius_squared))
    diameter = 2.0 * radius
    if diameter < min_diameter or diameter > max_diameter:
        return None

    local_x = x - circle_x
    local_y = y - circle_y
    radial_error = np.hypot(local_x, local_y) - radius
    radial_rms = float(np.sqrt(np.mean(radial_error * radial_error)))
    if radial_rms > max_radial_rms:
        return None

    edge_band = max(0.02, 0.08 * radius)
    frame_score = float(np.mean(np.abs(radial_error) <= edge_band))
    if frame_score < min_frame_score:
        return None

    angles = np.mod(np.arctan2(local_y, local_x), 2.0 * np.pi)
    occupied_bins = np.unique(np.floor(angles / (2.0 * np.pi) * 36.0).astype(int))
    angular_coverage = float(occupied_bins.size / 36.0)
    if angular_coverage < min_angular_coverage:
        return None

    center = mean + circle_x * basis_u + circle_y * basis_v
    normal = eigenvectors[:, 0]
    normal /= np.linalg.norm(normal)
    if normal[2] > 0.0:
        normal = -normal

    return CircleGateEstimate(
        center=center,
        normal=normal,
        diameter=diameter,
        plane_rms=plane_rms,
        radial_rms=radial_rms,
        frame_score=frame_score,
        angular_coverage=angular_coverage,
    )
