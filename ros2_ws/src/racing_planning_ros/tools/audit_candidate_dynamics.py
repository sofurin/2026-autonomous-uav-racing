"""Numerical extrema of candidate position curves, not vehicle certification.

Ideal tilt assumes world Z up, g=9.81, positive upright thrust, no drag or
controller error: a = -g e_z + c b_z. This is the zero-drag specialization of
Faessler et al., Eq. (2), https://rpg.ifi.uzh.ch/docs/RAL18_Faessler.pdf .
Unknown yaw/actuator/tracking constraints are not inferred from this model.
"""
import json
from functools import reduce
from pathlib import Path
import sys

import numpy as np
from numpy.polynomial import polynomial as poly

from audit_passage_curve import unit_interval_roots, xyz


def reconstruct_pieces(samples, durations):
    values = np.asarray(samples, dtype=float)
    times = np.asarray(durations, dtype=float)
    if (times.ndim != 1 or not 1 <= len(times) <= 4 or
            values.shape != (32 * len(times) + 1, 3) or
            not np.all(np.isfinite(values)) or not np.all(np.isfinite(times)) or np.any(times <= 0)):
        raise ValueError('bounded finite piece/sample data required')
    u = np.linspace(0, 1, 33)
    pieces = []
    for i in range(len(times)):
        points = values[32*i:32*i+33]
        c = poly.polyfit(u, points, 5)
        if np.max(np.linalg.norm(poly.polyval(u, c).T - points, axis=1)) > 1e-7:
            raise ValueError('samples do not reconstruct a quintic')
        pieces.append(c)
    return pieces


def piece_dynamics(coefficients, duration):
    c = np.asarray(coefficients, dtype=float)
    if c.shape != (6, 3) or not np.all(np.isfinite(c)) or not np.isfinite(duration) or duration <= 0:
        raise ValueError('finite quintic and positive physical duration required')
    acceleration = poly.polyder(c, 2, axis=0) / duration**2
    if not np.all(np.isfinite(acceleration)):
        raise ValueError('derivative overflow')
    norm_squared = reduce(poly.polyadd, (poly.polymul(axis, axis) for axis in acceleration.T))
    extrema = [0., 1.] + unit_interval_roots(poly.polyder(norm_squared))
    peak_accel = np.sqrt(max(0., max(poly.polyval(t, norm_squared) for t in extrema)))
    vertical = acceleration[:, 2].copy(); vertical[0] += 9.81
    vertical_extrema = [0., 1.] + unit_interval_roots(poly.polyder(vertical))
    minimum_vertical = min(poly.polyval(t, vertical) for t in vertical_extrema)
    result = dict(maximum_acceleration_m_s2=float(peak_accel),
                  minimum_vertical_specific_thrust_m_s2=float(minimum_vertical),
                  upright_model_resolved=bool(minimum_vertical > 1e-8),
                  maximum_ideal_tilt_deg=None)
    if minimum_vertical <= 1e-8:
        return result
    horizontal_squared = reduce(poly.polyadd, (poly.polymul(axis, axis) for axis in acceleration[:, :2].T))
    # d(H/S^2) has numerator H' S - 2 H S'; S is strictly positive.
    numerator = poly.polysub(poly.polymul(poly.polyder(horizontal_squared), vertical),
                            2 * poly.polymul(horizontal_squared, poly.polyder(vertical)))
    extrema = [0., 1.] + unit_interval_roots(numerator)
    result['maximum_ideal_tilt_deg'] = float(max(np.degrees(np.arctan2(
        np.sqrt(max(0., poly.polyval(t, horizontal_squared))), poly.polyval(t, vertical))) for t in extrema))
    return result


def statistics(values):
    return {key: float(np.quantile(values, q)) for key, q in
            [('min', 0), ('median', .5), ('p95', .95), ('max', 1)]} if values else None


def main():
    run = Path(sys.argv[1]); rows = []
    for entry in json.loads((run / 'unified_plan_replay.json').read_text()):
        message = entry['message']
        if message['status'] != 1: continue
        if message['path_clearance_checked'] or message['crossing_authorized']:
            raise ValueError('uncertified shadow candidates required')
        durations = message['piece_durations_s']
        pieces = reconstruct_pieces([xyz(p) for p in message['trajectory_samples']], durations)
        results = [piece_dynamics(c, t) for c, t in zip(pieces, durations)]
        contacts = []
        # Interior knot acceleration is checked on both sides; the larger tilt
        # survives small reconstruction differences. This is a target-knot
        # diagnostic, not a replacement for the all-plane-contact audit.
        for i, gate in enumerate(message['planned_gates']):
            values = [poly.polyval(u, poly.polyder(pieces[j], 2, axis=0)) / durations[j]**2
                      for j, u in ((i, 1.), (i+1, 0.))]
            contacts.append(dict(track_id=gate['track_id'],
                                 acceleration_m_s2=max(float(np.linalg.norm(a)) for a in values),
                                 ideal_tilt_deg=max(float(np.degrees(np.arctan2(np.linalg.norm(a[:2]), a[2]+9.81)))
                                                    for a in values) if all(a[2]+9.81 > 1e-8 for a in values) else None))
        rows.append(dict(epoch=message['target_epoch'], frame=message['source_frame_index'],
                         shape=message['planned_gates'][0]['shape'], mask=message['planned_gates'][0]['source_mask'],
                         durations_s=durations, pieces=results, crossing_knots=contacts))
    if not rows: raise ValueError('no candidates')
    report = dict(candidates=len(rows),
                  maximum_acceleration_m_s2=statistics([max(p['maximum_acceleration_m_s2'] for p in r['pieces']) for r in rows]),
                  maximum_ideal_tilt_deg=statistics([max(p['maximum_ideal_tilt_deg'] for p in r['pieces'])
                      for r in rows if all(p['upright_model_resolved'] for p in r['pieces'])]),
                  unresolved_upright_candidates=sum(not all(p['upright_model_resolved'] for p in r['pieces']) for r in rows),
                  crossing_knot_ideal_tilt_deg=statistics([k['ideal_tilt_deg'] for r in rows for k in r['crossing_knots'] if k['ideal_tilt_deg'] is not None]),
                  last_piece_peak_acceleration_candidates=sum(r['pieces'][-1]['maximum_acceleration_m_s2'] >=
                      max(p['maximum_acceleration_m_s2'] for p in r['pieces']) - 1e-8 for r in rows),
                  last_piece_duration_s=statistics([r['durations_s'][-1] for r in rows]),
                  path_clearance_checked=False, crossing_authorized=False,
                  scope='Floating-point reconstructed polynomial extrema; ideal no-drag tilt, not actual attitude or execution feasibility.',
                  model_source='https://rpg.ifi.uzh.ch/docs/RAL18_Faessler.pdf, Eq. (2) with D=0')
    (run / 'candidate_dynamics_audit.json').write_text(json.dumps(report, indent=2))
    (run / 'candidate_dynamics_audit_frames.json').write_text(json.dumps(rows, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__': main()
