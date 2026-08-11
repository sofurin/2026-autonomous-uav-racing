"""D435 depth-image projection helpers."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float


def crop_depth_roi(
    depth_mm: np.ndarray,
    intrinsics: CameraIntrinsics,
    *,
    x_min_fraction: float,
    x_max_fraction: float,
    y_min_fraction: float,
    y_max_fraction: float,
) -> tuple[np.ndarray, CameraIntrinsics]:
    """Crop a depth image while preserving camera-frame projection geometry."""
    depth = np.asarray(depth_mm)
    if depth.ndim != 2:
        raise ValueError("depth_mm must be a two-dimensional image")
    fractions = (
        x_min_fraction,
        x_max_fraction,
        y_min_fraction,
        y_max_fraction,
    )
    if not all(np.isfinite(value) for value in fractions):
        raise ValueError("ROI fractions must be finite")
    if not 0.0 <= x_min_fraction < x_max_fraction <= 1.0:
        raise ValueError("horizontal ROI fractions must satisfy 0 <= min < max <= 1")
    if not 0.0 <= y_min_fraction < y_max_fraction <= 1.0:
        raise ValueError("vertical ROI fractions must satisfy 0 <= min < max <= 1")

    height, width = depth.shape
    x_min = int(np.floor(width * x_min_fraction))
    x_max = int(np.ceil(width * x_max_fraction))
    y_min = int(np.floor(height * y_min_fraction))
    y_max = int(np.ceil(height * y_max_fraction))
    cropped = depth[y_min:y_max, x_min:x_max]
    cropped_intrinsics = CameraIntrinsics(
        fx=intrinsics.fx,
        fy=intrinsics.fy,
        cx=intrinsics.cx - x_min,
        cy=intrinsics.cy - y_min,
    )
    return cropped, cropped_intrinsics


def depth_to_point_cloud(
    depth_mm: np.ndarray,
    intrinsics: CameraIntrinsics,
    *,
    min_depth_m: float = 0.30,
    max_depth_m: float = 5.00,
    pixel_stride: int = 1,
) -> tuple[np.ndarray, np.ndarray]:
    """Project a 16-bit millimetre depth image into the optical frame.

    Returns ``(points, pixels)`` where points are ``(x, y, z)`` in metres
    and pixels are the corresponding integer ``(u, v)`` image coordinates.
    Invalid and out-of-range depth samples are omitted.
    """
    depth = np.asarray(depth_mm)
    if depth.ndim != 2:
        raise ValueError("depth_mm must be a two-dimensional image")
    if intrinsics.fx <= 0.0 or intrinsics.fy <= 0.0:
        raise ValueError("focal lengths must be positive")
    if min_depth_m < 0.0 or max_depth_m <= min_depth_m:
        raise ValueError("depth limits must be non-negative and increasing")
    if pixel_stride < 1:
        raise ValueError("pixel_stride must be at least one")

    height, width = depth.shape
    v_grid, u_grid = np.mgrid[0:height:pixel_stride, 0:width:pixel_stride]
    z = depth[::pixel_stride, ::pixel_stride].astype(np.float64) * 0.001
    valid = np.isfinite(z) & (z >= min_depth_m) & (z <= max_depth_m)

    z_valid = z[valid]
    u_valid = u_grid[valid].astype(np.float64)
    v_valid = v_grid[valid].astype(np.float64)
    x = (u_valid - intrinsics.cx) * z_valid / intrinsics.fx
    y = (v_valid - intrinsics.cy) * z_valid / intrinsics.fy

    points = np.column_stack((x, y, z_valid))
    pixels = np.column_stack((u_grid[valid], v_grid[valid])).astype(np.int64)
    return points, pixels
