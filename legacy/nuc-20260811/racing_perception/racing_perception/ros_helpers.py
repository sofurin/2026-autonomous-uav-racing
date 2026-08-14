"""Pure conversions used at the ROS message boundary."""

from __future__ import annotations

import numpy as np


def depth_buffer_to_array(
    data: bytes | bytearray | memoryview,
    *,
    width: int,
    height: int,
    step: int,
    is_bigendian: bool,
) -> np.ndarray:
    """Decode a ROS ``16UC1`` image buffer, including row padding."""
    if width <= 0 or height <= 0:
        raise ValueError("image dimensions must be positive")
    if step < width * 2 or step % 2 != 0:
        raise ValueError("step is invalid for a 16-bit single-channel image")
    if len(data) < height * step:
        raise ValueError("image buffer is shorter than height times step")

    dtype = np.dtype(">u2" if is_bigendian else "<u2")
    rows = np.frombuffer(data, dtype=dtype, count=height * step // 2)
    rows = rows.reshape(height, step // 2)
    return rows[:, :width].astype(np.uint16, copy=True)


def normal_to_quaternion(normal: np.ndarray) -> tuple[float, float, float, float]:
    """Return an ``(x, y, z, w)`` rotation from +Z onto ``normal``."""
    target = np.asarray(normal, dtype=np.float64)
    if target.shape != (3,) or not np.all(np.isfinite(target)):
        raise ValueError("normal must be a finite three-vector")
    magnitude = float(np.linalg.norm(target))
    if magnitude <= 1e-12:
        raise ValueError("normal must not be zero")
    target = target / magnitude

    dot = float(target[2])
    if dot >= 1.0 - 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    if dot <= -1.0 + 1e-12:
        return (1.0, 0.0, 0.0, 0.0)

    scale = float(np.sqrt(2.0 * (1.0 + dot)))
    x = -float(target[1]) / scale
    y = float(target[0]) / scale
    z = 0.0
    w = scale / 2.0
    return (x, y, z, w)
