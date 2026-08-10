"""Geometry checks for a hollow rectangular gate point cluster."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class SquareGateEstimate:
    center: np.ndarray
    normal: np.ndarray
    width: float
    height: float
    plane_rms: float
    frame_score: float


def estimate_square_gate(
    points: np.ndarray,
    *,
    min_size: float = 0.20,
    max_size: float = 5.00,
    min_frame_score: float = 0.55,
    max_plane_rms: float = 0.08,
) -> SquareGateEstimate | None:
    """Estimate a gate pose from points sampled along its four frame edges.

    The smallest PCA axis supplies the gate-plane normal. A bounded angular
    search in that plane finds the minimum-area rectangle. The candidate is
    accepted only when most points lie near its boundary rather than filling
    the interior, which rejects walls and other solid planar surfaces.
    """
    cloud = np.asarray(points, dtype=np.float64)
    if cloud.ndim != 2 or cloud.shape[1] != 3:
        raise ValueError("points must have shape (N, 3)")
    if min_size <= 0.0 or max_size <= min_size:
        raise ValueError("size limits must be positive and increasing")
    if not 0.0 <= min_frame_score <= 1.0:
        raise ValueError("min_frame_score must be between zero and one")

    cloud = cloud[np.all(np.isfinite(cloud), axis=1)]
    if cloud.shape[0] < 20:
        return None

    mean = np.mean(cloud, axis=0)
    centered = cloud - mean
    covariance = centered.T @ centered / cloud.shape[0]
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    normal = eigenvectors[:, 0]
    plane_rms = float(np.sqrt(max(0.0, eigenvalues[0])))
    if plane_rms > max_plane_rms:
        return None

    basis_u = eigenvectors[:, 2]
    basis_v = eigenvectors[:, 1]
    projected = np.column_stack((centered @ basis_u, centered @ basis_v))

    best: tuple[float, np.ndarray, np.ndarray, tuple[float, float, float, float]] | None = None
    for angle in np.linspace(0.0, np.pi / 2.0, 181, endpoint=False):
        cosine = float(np.cos(angle))
        sine = float(np.sin(angle))
        axis_x = cosine * basis_u + sine * basis_v
        axis_y = -sine * basis_u + cosine * basis_v
        x = cosine * projected[:, 0] + sine * projected[:, 1]
        y = -sine * projected[:, 0] + cosine * projected[:, 1]
        x_min, x_max = np.percentile(x, (1.0, 99.0))
        y_min, y_max = np.percentile(y, (1.0, 99.0))
        area = float((x_max - x_min) * (y_max - y_min))
        if best is None or area < best[0]:
            best = (area, axis_x, axis_y, (float(x_min), float(x_max), float(y_min), float(y_max)))

    assert best is not None
    _, axis_x, axis_y, bounds = best
    x_min, x_max, y_min, y_max = bounds
    local_x = centered @ axis_x
    local_y = centered @ axis_y
    width = x_max - x_min
    height = y_max - y_min
    x_mid = (x_min + x_max) / 2.0
    y_mid = (y_min + y_max) / 2.0

    if width < height:
        width, height = height, width
        axis_x, axis_y = axis_y, axis_x
        local_x, local_y = local_y, local_x
        x_mid, y_mid = y_mid, x_mid

    if width < min_size or height < min_size or width > max_size or height > max_size:
        return None
    if width / height > 2.0:
        return None

    edge_band = max(0.02, 0.06 * min(width, height))
    distance_to_edge = np.minimum(
        np.abs(np.abs(local_x - x_mid) - width / 2.0),
        np.abs(np.abs(local_y - y_mid) - height / 2.0),
    )
    frame_score = float(np.mean(distance_to_edge <= edge_band))
    if frame_score < min_frame_score:
        return None

    center = mean + x_mid * axis_x + y_mid * axis_y
    normal = np.cross(axis_x, axis_y)
    normal /= np.linalg.norm(normal)
    if normal[2] > 0.0:
        normal = -normal

    return SquareGateEstimate(
        center=center,
        normal=normal,
        width=float(width),
        height=float(height),
        plane_rms=plane_rms,
        frame_score=frame_score,
    )
