"""Offline directional-error comparison; never changes flight admission.

Under the SAME configured isotropic transform-rotation ball, compute the exact
real-arithmetic center-displacement interval along each source gate axis. Keep
all other scalar budget terms. This is ordinary float64 diagnostic arithmetic,
not an outward-rounded online certificate or a calibration of those bounds.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


def rotation_displacement_interval(point, axis, theta):
    point, axis = np.asarray(point, dtype=float), np.asarray(axis, dtype=float)
    if (point.shape != (3,) or axis.shape != (3,) or
            not np.isfinite(np.r_[point, axis, theta]).all() or
            abs(np.linalg.norm(axis) - 1) > 1e-9 or not 0 <= theta <= math.pi):
        raise ValueError('finite 3D point, unit axis and rotation radius in [0, pi] required')
    radius = float(np.linalg.norm(point))
    if not math.isfinite(radius):
        raise ValueError('point norm overflow')
    if radius == 0 or theta == 0:
        return 0., 0.
    projection = float(axis @ point)
    # A rotation ball maps one point to a spherical cap. Extremal projection
    # occurs at the closest/farthest cap angle to the requested axis.
    angle = math.acos(float(np.clip(projection / radius, -1, 1)))
    return (radius * math.cos(min(math.pi, angle + theta)) - projection,
            radius * math.cos(max(0., angle - theta)) - projection)


def xyz(point):
    return np.array([point[k] for k in 'xyz'])


def rotation(q):
    values = np.array([q[k] for k in 'xyzw'])
    if not np.isfinite(values).all() or abs(np.linalg.norm(values) - 1) > 1e-6:
        raise ValueError('unit source quaternion required')
    return Rotation.from_quat(values).as_matrix()


def stamp(message):
    t = message['header']['stamp']
    return t['sec'], t['nanosec']


def stats(values):
    return dict(minimum=float(min(values)), median=float(np.median(values)), maximum=float(max(values)))


def audit(telemetry_path, shadows_path, snapshots_path, body_audit_path, profile_path):
    telemetry = json.loads(telemetry_path.read_text())
    shadows = json.loads(shadows_path.read_text())
    snapshots = json.loads(snapshots_path.read_text())
    body_audit = json.loads(body_audit_path.read_text())
    params = next(iter(yaml.safe_load(profile_path.read_text()).values()))['ros__parameters']
    theta = params['openvins.transform_rotation_uncertainty_rad']
    prefix = 'openvins.imu_from_camera_depth_optical.'
    camera_t = np.array([params[prefix + 'translation.' + k] for k in 'xyz'])
    camera_r = rotation({k: params[prefix + 'rotation.' + k] for k in 'xyzw'})
    def index_unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result: raise ValueError('duplicate source identity')
            result[key] = value
        return result
    raw = index_unique((stamp(m), m) for _, m in telemetry['/perception/gates/detections'])
    messages = index_unique(((receipt, m['target_epoch'], m['source_frame_index']), m) for receipt, m in shadows)
    bodies = index_unique(((r['receipt_s'], r['epoch'], r['frame']), r) for r in body_audit['rows'])
    # Body audit must be derived from these exact shadows/snapshots.
    for path in (shadows_path, snapshots_path):
        if body_audit['input_sha256'].get(str(path)) != hashlib.sha256(path.read_bytes()).hexdigest():
            raise ValueError('body audit input fingerprint mismatch')
    rows = []
    for row in snapshots['frames']:
        if (row['shape'], row['mask']) != (1, 1): continue
        key = row['receipt_s'], row['epoch'], row['frame']
        if key not in bodies: raise ValueError('missing source body projection')
        m, body = messages[key], bodies[key]
        gates = [g for g in m['planned_gates'] if g['complete_frame'] and (g['shape'], g['source_mask']) == (1, 1)]
        if len(gates) != 1: raise ValueError('unique complete source rectangle required')
        g = gates[0]; snapshot = row['frame_snapshot']; ledger = row['source_error_ledger']
        if len(snapshot) != 25 or np.linalg.norm(xyz(g['plane_pose']['position']) - snapshot[16:19]) > 1e-8:
            raise ValueError('source frame geometry mismatch')
        vio_r = rotation(dict(zip('xyzw', snapshot[4:8])))
        world_r, world_t = vio_r @ camera_r, np.array(snapshot[1:4]) + vio_r @ camera_t
        detections = raw[stamp(m)]['detections']
        matches = [d for d in detections if d['shape'] == 1 and not d['is_partial'] and
                   np.linalg.norm(world_r @ xyz(d['pose']['position']) + world_t - snapshot[16:19]) < 1e-7]
        if len(matches) != 1: raise ValueError('exact single source detection required')
        detection = matches[0]; point = xyz(detection['pose']['position']); axes = rotation(detection['pose']['orientation'])
        # The tracked axes must still describe this raw source, up to sign.
        gate_axes = rotation(g['plane_pose']['orientation'])
        if np.max(abs(abs(gate_axes.T @ world_r @ axes) - np.eye(3))) > 1e-7:
            raise ValueError('tracked axes differ from source axes')
        old = float(np.linalg.norm(point)) * theta
        if (abs(old - ledger['range_rotation_m']) > 1e-9 or
                abs(detection['plane_rms_m'] - ledger['plane_rms_m']) > 1e-9 or
                abs(params['adapter.rectangle.center_uncertainty_m'] - ledger['detector_base_m']) > 1e-9 or
                abs(params['openvins.transform_translation_uncertainty_m'] - ledger['transform_translation_m']) > 1e-9 or
                abs(sum(ledger.values()) - row['center_error_m']) > 1e-9 or abs(ledger['residual_m']) > 1e-9):
            raise ValueError('source scalar ledger mismatch')
        directional = {}
        for i, name in enumerate(('width', 'height', 'normal')):
            low, high = rotation_displacement_interval(point, axes[:, i], theta)
            bound = max(-low, high)
            directional[name] = dict(rotation_interval_m=[low, high], rotation_absolute_bound_m=bound,
                                     total_center_bound_m=row['center_error_m'] - old + bound,
                                     saved_per_side_m=old - bound)
        variants = {}
        opening = np.array(body['opening_assumption_m'])
        a = m['source_assessment']
        for name, v in body['variants'].items():
            free = (opening - np.array([v['projected_width_m'], v['projected_height_m']])) / 2
            bounds = np.array([directional[k]['total_center_bound_m'] for k in ('width', 'height')])
            variants[name] = {str(t): dict(
                isotropic_margin_m=v['tracking_scenarios'][str(t)]['position_region_margin_m'],
                directional_margin_m=float(min(free - bounds - a['assumed_safety_margin_m'] - max(t, a['assumed_tracking_error_m']))))
                for t in (.02, .08, .16)}
        rows.append(dict(epoch=row['epoch'], frame=row['frame'], receipt_s=row['receipt_s'],
                         directional=directional, variants=variants))
    if not rows: raise ValueError('no complete source rectangles')
    summary = {k: dict(saved_per_side_m=stats([r['directional'][k]['saved_per_side_m'] for r in rows]))
               for k in ('width', 'height', 'normal')}
    changes = {name: {str(t): dict(
        isotropic_positive=sum(r['variants'][name][str(t)]['isotropic_margin_m'] > 1e-9 for r in rows),
        directional_positive=sum(r['variants'][name][str(t)]['directional_margin_m'] > 1e-9 for r in rows))
        for t in (.02, .08, .16)} for name in rows[0]['variants']}
    return dict(source_publications=len(rows), summary=summary, position_scenarios=changes, rows=rows,
        input_sha256={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in
                      (telemetry_path, shadows_path, snapshots_path, body_audit_path, profile_path)},
        path_clearance_checked=False, crossing_authorized=False,
        scope='Exact directional transform-rotation comparison under existing configured bounds; detector base, RMS, translation, tracking and safety retained. Assumed opening, source-time body only. Unknown rectangle in-plane error remains unknown. No trajectory/angular admission, survey or independent flight trials.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('telemetry', 'shadows', 'snapshots', 'body_audit', 'profile'): parser.add_argument(name, type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = audit(args.telemetry, args.shadows, args.snapshots, args.body_audit, args.profile)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({k: v for k, v in result.items() if k not in ('rows', 'input_sha256')}, indent=2))
