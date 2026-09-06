"""Conditional box geometry for offline diagnostics; no flight authority.

Dimensions and center offset are in body coordinates. The rotation maps body
coordinates into gate coordinates. Offsets are relative to the planned point.
The angular bound is an SO(3) ball about that rotation, not a measured flight
limit. All callers must supply it explicitly, including zero for snapshots.
"""
import itertools

import numpy as np


def projected_intervals(dimensions_m, body_to_gate, center_offset_body_m,
                        attitude_error_rad):
    """Axis supports over all box corners and all rotations in the given ball.

    Rotating a corner v through at most delta maximizes n.v at its norm when
    n is reachable; otherwise the maximum lies on the angular ball boundary.
    Maxima commute over the eight vertices and the rotation set. Thus these
    are tight per-axis intervals, though their Cartesian product is conservative.
    """
    size = np.asarray(dimensions_m, dtype=float)
    matrix = np.asarray(body_to_gate, dtype=float)
    offset = np.asarray(center_offset_body_m, dtype=float)
    delta = float(attitude_error_rad)
    if (size.shape != (3,) or offset.shape != (3,) or matrix.shape != (3, 3) or
            not np.all(np.isfinite(size)) or np.any(size <= 0) or
            not np.all(np.isfinite(offset)) or not np.all(np.isfinite(matrix)) or
            not np.isfinite(delta) or not 0 <= delta <= np.pi or
            not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-9, rtol=0) or
            abs(np.linalg.det(matrix) - 1) > 1e-9):
        raise ValueError('finite positive box, proper rotation, offset and [0, pi] angle required')
    corners = (np.array(list(itertools.product([-1, 1], repeat=3))) * size / 2 + offset) @ matrix.T
    if not np.all(np.isfinite(corners)):
        raise ValueError('box corner overflow')
    if delta == 0:
        return corners.min(axis=0), corners.max(axis=0)
    radii = np.linalg.norm(corners, axis=1)
    if not np.all(np.isfinite(radii)):
        raise ValueError('corner radius overflow')

    def support(sign):
        cosine = np.divide(sign * corners, radii[:, None],
                           out=np.zeros_like(corners), where=radii[:, None] > 0)
        angles = np.arccos(np.clip(cosine, -1, 1))
        return np.max(radii[:, None] * np.cos(np.maximum(angles - delta, 0)), axis=0)

    return -support(-1), support(1)


def rectangle_budget(polygon, old_body_size, body_lower, body_upper,
                     extra_position_error, target):
    """Replace only body erosion of an UNMERGED aligned rectangular region.

    Caller must establish that all underlying hypotheses share these axes and
    that old_body_size was the common plane footprint. This operation does not
    invert general polygon erosion or a full/partial merged intersection.
    Existing tracking, safety and local pose erosion stay in the input region;
    extra_position_error is deducted once in addition to those retained terms.
    """
    polygon = np.asarray(polygon, dtype=float)
    old = np.asarray(old_body_size, dtype=float)
    low = np.asarray(body_lower, dtype=float)
    high = np.asarray(body_upper, dtype=float)
    target = np.asarray(target, dtype=float)
    extra = float(extra_position_error)
    if (polygon.shape != (4, 2) or not np.all(np.isfinite(polygon)) or
            any(x.shape != (2,) or not np.all(np.isfinite(x)) for x in (old, low, high, target)) or
            np.any(old <= 0) or np.any(high <= low) or not np.isfinite(extra) or extra < 0):
        raise ValueError('finite rectangular region, valid extents and error required')
    pmin, pmax = polygon.min(axis=0), polygon.max(axis=0)
    expected = np.array(list(itertools.product(*zip(pmin, pmax))))
    if (np.any(pmax - pmin <= 1e-9) or
            np.max(np.min(np.linalg.norm(expected[:, None] - polygon[None, :], axis=2), axis=1)) > 1e-7):
        raise ValueError('only four distinct aligned rectangle corners are supported')
    # For inward +axis, shrink by -body_lower; for inward -axis, by body_upper.
    lower = pmin - old / 2 - low + extra
    upper = pmax + old / 2 - high - extra
    widths = upper - lower
    return dict(nonempty=bool(np.all(widths > 1e-9)),
                minimum_width_m=float(np.min(widths)),
                widths_m=widths.tolist(), center_m=((lower + upper) / 2).tolist(),
                target_margin_m=float(min(np.min(target - lower), np.min(upper - target))))
