"""Conditional whole-body envelope at a known planar opening.

Bernstein convex hulls bound position/acceleration/jerk over time intervals.
An ideal no-drag, constant-heading attitude and an angular-rate bound enclose
body rotation on each interval. Floating-point guards are NOT a formal interval
arithmetic proof. Unknown gate geometry/direction, tracking and unseen space
remain outside this diagnostic. No returned status grants flight authority.
"""
import itertools
from math import comb

import numpy as np
from numpy.polynomial import polynomial as poly


def polynomial_bounds(coefficients, lo, hi):
    c = np.asarray(coefficients, dtype=float)
    if (c.ndim != 2 or not 1 <= len(c) <= 6 or not np.all(np.isfinite(c)) or
            not 0 <= lo < hi <= 1):
        raise ValueError('finite bounded polynomial and unit subinterval required')
    degree = len(c)-1
    shifted = np.zeros_like(c)
    for j in range(degree+1):
        shifted[j] = sum(c[k] * comb(k, j) * lo**(k-j) * (hi-lo)**j for k in range(j, degree+1))
    bernstein = np.array([sum(shifted[j] * comb(i, j) / comb(degree, j) for j in range(i+1))
                          for i in range(degree+1)])
    guard = 1e-9 * max(1., float(np.max(abs(bernstein))))
    return bernstein.min(axis=0)-guard, bernstein.max(axis=0)+guard


def ideal_rotation(acceleration, yaw):
    a = np.asarray(acceleration, dtype=float)
    if a.shape != (3,) or not np.all(np.isfinite(a)) or not np.isfinite(yaw):
        raise ValueError('finite acceleration and heading required')
    thrust = a + [0, 0, 9.81]
    if thrust[2] <= 1e-8: raise ValueError('upright positive vertical thrust required')
    z = thrust / np.linalg.norm(thrust)
    x = np.cross([-np.sin(yaw), np.cos(yaw), 0], z)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def lower_support(corners, axes, angle):
    # Minimum projection of all corners over every rotation within angle.
    radii = np.linalg.norm(corners, axis=1)
    cosine = np.divide(-corners @ axes.T, radii[:, None],
                       out=np.zeros((len(corners), len(axes))), where=radii[:, None] > 0)
    separation = np.arccos(np.clip(cosine, -1, 1))
    return -np.max(radii[:, None] * np.cos(np.maximum(separation-angle, 0)), axis=0) - 1e-9


def attitude_change_bound(acceleration, jerk, duration, lo, hi):
    amin, amax = polynomial_bounds(acceleration, lo, hi)
    minimum_vertical = amin[2]+9.81
    if minimum_vertical <= 1e-8: return None
    jmin, jmax = polynomial_bounds(jerk, lo, hi)
    maximum_jerk = np.linalg.norm(np.maximum(abs(jmin), abs(jmax)))
    max_thrust = np.linalg.norm(np.maximum(abs(amin+[0, 0, 9.81]), abs(amax+[0, 0, 9.81])))
    # ||z'|| <= J/min_thrust; ||x'|| <= ||z'||/min|y_heading x z|.
    # min|y_heading x z| >= min(z_z) >= minimum_vertical/max_thrust.
    # ||omega||^2 = .5 ||R'||_F^2 <= kz^2 + kx^2 + kz*kx.
    kz = maximum_jerk/minimum_vertical
    kx = kz*max_thrust/minimum_vertical
    return float(np.sqrt(kz*kz+kx*kx+kz*kx)*duration*(hi-lo)/2 + 1e-9)


def slab_support_margin(local, lo, hi, corners, edge_normals, edge_bounds,
                        edge_errors, angle, padding):
    """Lower-bound edge clearance only for points with |gate-normal z|<=padding.

    For every lambda, e.p >= (e+lambda*n).p - |lambda|*padding in
    the slab. Support the WHOLE uncertain body/trajectory in the mixed direction,
    then maximize these valid lower bounds. No fitted plane/uncertainty changes.
    Finite multipliers can miss a certificate; they cannot enlarge free space.
    """
    local=np.asarray(local,dtype=float); corners=np.asarray(corners,dtype=float)
    normals=np.asarray(edge_normals,dtype=float); bounds=np.asarray(edge_bounds,dtype=float)
    errors=np.asarray(edge_errors,dtype=float)
    if (local.shape!=(6,3) or corners.shape!=(8,3) or normals.ndim!=2 or
            normals.shape[1]!=2 or not 1<=len(normals)<=32 or
            bounds.shape!=(len(normals),) or errors.shape!=(len(normals),) or
            not np.all(np.isfinite(np.r_[local.ravel(),corners.ravel(),normals.ravel(),bounds,errors])) or
            np.any(abs(np.linalg.norm(normals,axis=1)-1)>1e-9) or np.any(errors<0) or
            not 0<=lo<=hi<=1 or not 0<=angle<=np.pi or not np.isfinite(padding) or padding<0):
        raise ValueError('finite bounded slab-support geometry required')
    weights=np.array([-4.,-2.,-1.,-.75,-.5,-.375,-.25,-.125,-.0625,0.,
                       .0625,.125,.25,.375,.5,.75,1.,2.,4.])
    directions=np.concatenate([np.broadcast_to(normals[:,None,:],(len(normals),len(weights),2)),
                               np.broadcast_to(weights[None,:,None],(len(normals),len(weights),1))],axis=2).reshape(-1,3)
    lengths=np.linalg.norm(directions,axis=1)
    coefficients=local@directions.T
    if lo==hi:
        position=poly.polyval(lo,coefficients)
        position-=1e-9*max(1.,float(np.max(abs(position))))
    else:
        position,_=polynomial_bounds(coefficients,lo,hi)
    support=lower_support(corners,directions/lengths[:,None],angle)*lengths
    lower=(position+support).reshape(len(normals),len(weights))-abs(weights)*padding
    per_edge=np.max(lower,axis=1)-bounds-errors
    return float(min(per_edge)-1e-9*max(1.,float(np.max(abs(lower)))))


def check_gate_envelope(pieces, durations, gate_rotation, gate_center, opening_polygon,
                        extra_position_error_m, center_offset_body_m, attitude_error_rad,
                        normal_padding_m, yaw, max_intervals=4096, *,
                        body_dimensions_m=(.4, .4, .2), body_padding_m=(0., 0., 0.),
                        extra_normal_position_error_m=None, edge_position_errors_m=None,
                        use_slab_clipped_support=False, max_subdivision_depth=12):
    """Require the whole body projection inside the opening while it may overlap.

    The polygon already includes tracking/safety/local error erosion, but NO body
    erosion. Extra position error shrinks its edges and enlarges the normal
    interaction window. Normal padding holds remaining normal-direction budgets.
    Failing this conservative condition is not proof of an actual collision.
    Body dimensions and extra per-side body-frame padding are distinct inputs.
    Defaults preserve the previous expanded 400 x 400 x 200 mm box exactly.
    A separate normal error changes only the plane-interaction window; edge
    erosion still uses extra_position_error_m. None retains the isotropic model.
    Optional per-edge errors follow polygon edge order and override only erosion.
    Subdivision depth is bounded and defaults to the original 12; increasing it
    changes numerical resolution only, never body size or uncertainty budgets.
    Slab-clipped support is opt-in; it retains all uncertainty and limits the
    checked body points to those that may interact with the padded gate plane.
    """
    matrix = np.asarray(gate_rotation, dtype=float)
    center = np.asarray(gate_center, dtype=float)
    polygon = np.asarray(opening_polygon, dtype=float)
    offset = np.asarray(center_offset_body_m, dtype=float)
    size = np.asarray(body_dimensions_m, dtype=float)
    body_padding = np.asarray(body_padding_m, dtype=float)
    normal_error = extra_position_error_m if extra_normal_position_error_m is None else extra_normal_position_error_m
    if (matrix.shape != (3, 3) or not np.all(np.isfinite(matrix)) or
            not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-9, rtol=0) or abs(np.linalg.det(matrix)-1) > 1e-9 or
            center.shape != (3,) or offset.shape != (3,) or not np.all(np.isfinite(center)) or not np.all(np.isfinite(offset)) or
            size.shape != (3,) or not np.all(np.isfinite(size)) or np.any(size <= 0) or
            body_padding.shape != (3,) or not np.all(np.isfinite(body_padding)) or np.any(body_padding < 0) or
            polygon.ndim != 2 or polygon.shape[1] != 2 or not 3 <= len(polygon) <= 32 or not np.all(np.isfinite(polygon)) or
            not np.isfinite(extra_position_error_m) or extra_position_error_m < 0 or
            not np.isfinite(normal_error) or normal_error < 0 or
            not np.isfinite(normal_padding_m) or normal_padding_m < 0 or not 0 <= attitude_error_rad <= np.pi or
            not np.isfinite(yaw) or not 1 <= max_intervals <= 16384 or
            type(max_subdivision_depth) is not int or not 0 <= max_subdivision_depth <= 20 or
            not 1 <= len(pieces) <= 4 or len(pieces) != len(durations) or
            not np.all(np.isfinite(durations)) or np.any(np.array(durations) <= 0)):
        raise ValueError('explicit valid opening, body and uncertainty assumptions required')
    edges = np.roll(polygon, -1, axis=0)-polygon
    lengths = np.linalg.norm(edges, axis=1)
    if np.any(lengths < 1e-10): raise ValueError('degenerate opening edge')
    normals = np.column_stack([-edges[:, 1], edges[:, 0]]) / lengths[:, None]
    area = np.sum(polygon[:, 0]*np.roll(polygon[:, 1], -1)-polygon[:, 1]*np.roll(polygon[:, 0], -1))
    if abs(area) < 1e-10: raise ValueError('zero opening area')
    if area < 0: normals = -normals
    bounds = np.sum(normals*polygon, axis=1)
    if np.any(normals @ polygon.T < bounds[:, None]-1e-8): raise ValueError('nonconvex opening')
    edge_errors = np.full(len(polygon), extra_position_error_m) if edge_position_errors_m is None else np.asarray(edge_position_errors_m, dtype=float)
    if edge_errors.shape != (len(polygon),) or not np.all(np.isfinite(edge_errors)) or np.any(edge_errors < 0):
        raise ValueError('one finite nonnegative error per opening edge required')
    axes = np.vstack([np.column_stack([normals, np.zeros(len(normals))]), [0, 0, 1], [0, 0, -1]])
    body = np.array(list(itertools.product([-1, 1], repeat=3))) * (size/2+body_padding) + offset
    radius = np.max(np.linalg.norm(body, axis=1))
    if not np.isfinite(radius): raise ValueError('body radius overflow')
    padding = normal_padding_m + normal_error
    work = 0; possible_intervals = 0; min_margin = None; elapsed = 0.

    def report(status, **detail):
        return dict(status=status, intervals_checked=work, interacting_intervals=possible_intervals,
                    minimum_enclosed_margin_m=min_margin, path_clearance_checked=False,
                    crossing_authorized=False, **detail)

    for c, duration in zip(pieces, durations):
        c = np.asarray(c, dtype=float)
        if c.shape != (6, 3) or not np.all(np.isfinite(c)): raise ValueError('finite quintic required')
        local = c @ matrix; local[0] -= center @ matrix
        acceleration = poly.polyder(c, 2, axis=0)/duration**2
        jerk = poly.polyder(c, 3, axis=0)/duration**3
        stack = [(0., 1., 0)]
        while stack:
            if work >= max_intervals: return report('work_limit')
            lo, hi, depth = stack.pop(); work += 1
            pmin, pmax = polynomial_bounds(local, lo, hi)
            if pmin[2] > radius+padding or pmax[2] < -radius-padding: continue
            angular_change = attitude_change_bound(acceleration, jerk, duration, lo, hi)
            mid = (lo+hi)/2
            if angular_change is None:
                if depth >= max_subdivision_depth: return report('attitude_unresolved')
                stack.extend([(mid, hi, depth+1), (lo, mid, depth+1)]); continue
            angle = min(np.pi, attitude_error_rad + angular_change)
            rotation = ideal_rotation(poly.polyval(mid, acceleration), yaw)
            corners = body @ rotation.T @ matrix
            support = lower_support(corners, axes, angle)
            if pmin[2]+support[-2] > padding or pmax[2]-support[-1] < -padding: continue
            possible_intervals += 1
            along_min, _ = polynomial_bounds(local[:, :2] @ normals.T, lo, hi)
            margin = float(np.min(along_min + support[:-2] - bounds - edge_errors))
            if use_slab_clipped_support and margin <= 1e-8:
                margin=max(margin,slab_support_margin(local,lo,hi,corners,normals,
                                                     bounds,edge_errors,angle,padding))
            if margin > 1e-8:
                min_margin = margin if min_margin is None else min(min_margin, margin)
                continue
            position = poly.polyval(mid, local)
            instantaneous = lower_support(corners, axes, attitude_error_rad)
            touches = position[2]+instantaneous[-2] <= padding and position[2]-instantaneous[-1] >= -padding
            mid_margin = float(np.min(normals @ position[:2]+instantaneous[:-2]-bounds-edge_errors))
            if use_slab_clipped_support and touches and mid_margin < -1e-8:
                mid_margin=max(mid_margin,slab_support_margin(local,mid,mid,corners,normals,
                                                             bounds,edge_errors,attitude_error_rad,padding))
            if touches and mid_margin < -1e-8:
                return report('envelope_condition_failed', witness_time_s=elapsed+mid*duration,
                              witness_margin_m=mid_margin)
            if depth >= max_subdivision_depth: return report('resolution_limit')
            stack.extend([(mid, hi, depth+1), (lo, mid, depth+1)])
        elapsed += duration
    return report('enclosed' if possible_intervals else 'no_interaction')
