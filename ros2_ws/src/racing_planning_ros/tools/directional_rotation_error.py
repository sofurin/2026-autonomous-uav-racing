"""Projection of point displacement under the same bounded SO(3) rotation.

No uncertainty parameter is reduced. This replaces a direction-independent
radius*angle bound with its directional spherical-cap bound, with float guards.
"""
import numpy as np


def rotation_projection_displacement(vector, unit_axis, angle):
    v = np.asarray(vector, dtype=float); axis = np.asarray(unit_axis, dtype=float)
    if (v.shape != (3,) or axis.shape != (3,) or not np.all(np.isfinite(v)) or
            not np.all(np.isfinite(axis)) or abs(np.linalg.norm(axis)-1) > 1e-9 or
            not np.isfinite(angle) or not 0 <= angle <= np.pi):
        raise ValueError('finite vector, unit projection axis and [0, pi] angle required')
    radius = float(np.linalg.norm(v))
    if not np.isfinite(radius): raise ValueError('vector radius overflow')
    if radius == 0 or angle == 0: return 0.
    along = min(radius, abs(float(v @ axis)))
    perpendicular = float(np.linalg.norm(np.cross(v, axis)))
    separation = float(np.arctan2(perpendicular, along))
    # With |n.v|=s, the larger displacement rotates toward the opposite axis.
    # Before that axis is reachable: s*(1-cos(theta)) + perpendicular*sin(theta).
    # Afterwards the maximum is r+s. The expression is monotone up to that cap.
    maximum = (radius+along if angle >= np.pi-separation else
               along*2*np.sin(angle/2)**2+perpendicular*np.sin(angle))
    return float(min(radius*angle, maximum)+1e-9*max(1., radius))
