"""Bounded OFFLINE terminal-time search through the production MINCO backend.

Explicit acceleration/ideal-tilt limits are experimental mathematical policy,
not calibrated vehicle limits. Every trial is re-solved at the original start
velocity and waypoints. Nominal plane contacts are checked again; body/position
uncertainty, unseen space and controller execution remain unresolved.
"""
import argparse
import copy
import json
from pathlib import Path
import subprocess

import numpy as np
from numpy.polynomial import polynomial as poly

from audit_candidate_dynamics import reconstruct_pieces, piece_dynamics, statistics
from audit_passage_curve import audit_plan, xyz


def request_from_message(message):
    durations = message['piece_durations_s']
    pieces = reconstruct_pieces([xyz(p) for p in message['trajectory_samples']], durations)
    velocity = pieces[0][1] / durations[0]
    acceleration = 2 * pieces[0][2] / durations[0]**2
    if np.linalg.norm(acceleration) > 1e-6:
        raise ValueError('unified zero-start-acceleration convention required')
    return dict(start=xyz(message['start_position']).tolist(), velocity=velocity.tolist(),
                waypoints=[xyz(g['crossing_target']).tolist() for g in message['planned_gates']] +
                          [xyz(message['terminal_position']).tolist()], durations=list(durations))


def solve_requests(binary, requests):
    if not 1 <= len(requests) <= 20000: raise ValueError('bounded nonempty requests required')
    lines = [str(len(requests))]
    for r in requests:
        durations = np.asarray(r['durations'], dtype=float)
        waypoints = np.asarray(r['waypoints'], dtype=float)
        if (durations.ndim != 1 or not 1 <= len(durations) <= 4 or
                waypoints.shape != (len(durations), 3) or
                np.any(durations < .25) or np.any(durations > 3) or sum(durations) > 10):
            raise ValueError('duration/waypoint bounds invalid')
        if np.shape(r['start']) != (3,) or np.shape(r['velocity']) != (3,):
            raise ValueError('three-dimensional start state required')
        numbers = np.r_[r['start'], r['velocity'], waypoints.ravel(), durations]
        if not np.all(np.isfinite(numbers)): raise ValueError('finite requests required')
        lines.append(str(len(durations)) + ' ' + ' '.join(format(x, '.17g') for x in numbers))
    output = subprocess.run([str(binary)], input='\n'.join(lines) + '\n', text=True,
                            capture_output=True, timeout=60, check=True)
    lines = output.stdout.splitlines()
    if len(lines) != len(requests): raise ValueError('backend result count mismatch')
    results = []
    for line, request in zip(lines, requests):
        tokens = line.split(); status, count = map(int, tokens[:2])
        if count == 0:
            if status == 0 or len(tokens) != 2: raise ValueError('invalid backend rejection')
            results.append(None); continue
        values = np.array([float(v) for v in tokens[2:]])
        if status != 0 or count != 32 * len(request['durations']) + 1 or len(values) != 12 + 3*count or not np.all(np.isfinite(values)):
            raise ValueError('invalid backend geometry')
        result = dict(initial_velocity=values[:3].tolist(), initial_acceleration=values[3:6].tolist(),
                      terminal_velocity=values[6:9].tolist(), terminal_acceleration=values[9:12].tolist(),
                      samples=values[12:].reshape(count, 3).tolist())
        if (np.max(abs(values[:3] - request['velocity'])) > 1e-7 or np.max(abs(values[3:12])) > 1e-7 or
                np.max(abs(np.array(result['samples'])[0] - request['start'])) > 1e-7 or
                np.max(abs(np.array(result['samples'])[32::32] - request['waypoints'])) > 1e-7):
            raise ValueError('re-solve changed required boundary or crossing waypoint')
        results.append(result)
    return results


def evaluate(message, result, durations, gate_knot_indices=None):
    pieces = reconstruct_pieces(result['samples'], durations)
    gates = message['planned_gates']
    if gate_knot_indices is None:
        gate_knot_indices = list(range(1, len(gates)+1))
    if (len(gate_knot_indices) != len(gates) or
            any(type(i) is not int or not 1 <= i < len(pieces) for i in gate_knot_indices) or
            any(a >= b for a, b in zip(gate_knot_indices, gate_knot_indices[1:]))):
        raise ValueError('ordered interior gate knot indices required')
    for gate, index in zip(gates, gate_knot_indices):
        if np.linalg.norm(np.asarray(result['samples'][32*index])-xyz(gate['crossing_target'])) > 1e-7:
            raise ValueError('gate knot does not match crossing target')
    dynamics = [piece_dynamics(c, t) for c, t in zip(pieces, durations)]
    trial = copy.deepcopy(message)
    trial['piece_durations_s'] = durations
    trial['trajectory_samples'] = [dict(zip('xyz', p)) for p in result['samples']]
    # Never attach the original immutable trajectory ID to re-solved geometry.
    trial['trajectory_content_id_sha256'] = ''
    geometry = audit_plan(trial)
    tilts = []
    for index in gate_knot_indices:
        for j, u in ((index-1, 1.), (index, 0.)):
            a = poly.polyval(u, poly.polyder(pieces[j], 2, axis=0)) / durations[j]**2
            if a[2] + 9.81 <= 1e-8: tilts.append(None)
            else: tilts.append(float(np.degrees(np.arctan2(np.linalg.norm(a[:2]), a[2]+9.81))))
    return dict(maximum_acceleration_m_s2=max(p['maximum_acceleration_m_s2'] for p in dynamics),
                maximum_ideal_tilt_deg=max(p['maximum_ideal_tilt_deg'] for p in dynamics)
                    if all(p['upright_model_resolved'] for p in dynamics) else None,
                crossing_ideal_tilt_deg=max(tilts) if all(t is not None for t in tilts) else None,
                nominal_contacts_inside=geometry['nominal_contacts_inside'],
                position_budget_contacts_inside=geometry['position_budget_contacts_inside'],
                contact_counts=[g['contact_count'] for g in geometry['gates']],
                durations_s=list(durations))


def meets_policy(metrics, maximum_acceleration, maximum_tilt):
    return (metrics['nominal_contacts_inside'] and
            1 <= len(metrics['contact_counts']) <= 3 and
            all(n == 1 for n in metrics['contact_counts']) and
            metrics['maximum_acceleration_m_s2'] <= maximum_acceleration and
            metrics['maximum_ideal_tilt_deg'] is not None and
            metrics['maximum_ideal_tilt_deg'] <= maximum_tilt)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('binary', type=Path)
    parser.add_argument('--maximum-acceleration', required=True, type=float)
    parser.add_argument('--maximum-ideal-tilt-deg', required=True, type=float)
    args = parser.parse_args()
    if not np.isfinite(args.maximum_acceleration) or args.maximum_acceleration <= 0 or not 0 < args.maximum_ideal_tilt_deg < 90:
        raise ValueError('explicit positive experimental limits required')
    messages = [r['message'] for r in json.loads((args.run / 'unified_plan_replay.json').read_text()) if r['message']['status'] == 1]
    if not messages or len(messages) > 2000: raise ValueError('bounded candidate dataset required')
    requests, groups = [], []
    for message in messages:
        if message['path_clearance_checked'] or message['crossing_authorized']:
            raise ValueError('uncertified candidates required')
        base = request_from_message(message); group = []
        for scale in (1., 1.5, 2., 2.5, 3.):
            request = copy.deepcopy(base); request['durations'][-1] *= scale
            if max(request['durations']) > 3 or sum(request['durations']) > 10: continue
            group.append(len(requests)); requests.append(request)
        groups.append(group)
    solved = solve_requests(args.binary, requests)
    rows = []
    baseline_error = 0.
    for message, group in zip(messages, groups):
        trials = []; selected = None
        for i in group:
            result = solved[i]
            if result is None:
                if i == group[0]: raise ValueError('baseline re-solve failed')
                trials.append(dict(backend_rejected=True)); continue
            if i == group[0]:
                error = float(np.max(np.linalg.norm(np.array(result['samples']) -
                              np.array([xyz(p) for p in message['trajectory_samples']]), axis=1)))
                baseline_error = max(baseline_error, error)
                if error > 1e-6: raise ValueError('original curve not reproduced by production backend')
            metrics = evaluate(message, result, requests[i]['durations'])
            accepted = meets_policy(metrics, args.maximum_acceleration, args.maximum_ideal_tilt_deg)
            metrics['meets_experimental_policy'] = accepted
            trials.append(metrics)
            if accepted and selected is None:
                selected = dict(metrics=metrics, samples=result['samples'])
        rows.append(dict(epoch=message['target_epoch'], frame=message['source_frame_index'],
                         shape=message['planned_gates'][0]['shape'], selected=selected, trials=trials))
    terminal_only_selected = sum(r['selected'] is not None for r in rows)
    # Only unresolved candidates spend more time before the last gate. Every
    # trial retains all boundary velocities/positions and the original stop point.
    fallback_requests, fallback_groups = [], []
    for index, (row, message) in enumerate(zip(rows, messages)):
        if row['selected'] is not None: continue
        base = request_from_message(message); group = []
        for approach_scale in (1.1, 1.25, 1.5):
            for terminal_scale in (1., 1.5, 2., 2.5, 3.):
                request = copy.deepcopy(base)
                request['durations'] = [t * approach_scale for t in base['durations'][:-1]] + [base['durations'][-1] * terminal_scale]
                if max(request['durations']) > 3 or sum(request['durations']) > 10: continue
                group.append(len(fallback_requests)); fallback_requests.append(request)
        fallback_groups.append((index, group))
    fallback_solved = []
    for start in range(0, len(fallback_requests), 2000):
        fallback_solved.extend(solve_requests(args.binary, fallback_requests[start:start+2000]))
    for index, group in fallback_groups:
        for i in group:
            result = fallback_solved[i]
            if result is None:
                rows[index]['trials'].append(dict(backend_rejected=True)); continue
            metrics = evaluate(messages[index], result, fallback_requests[i]['durations'])
            accepted = meets_policy(metrics, args.maximum_acceleration, args.maximum_ideal_tilt_deg)
            metrics['meets_experimental_policy'] = accepted
            rows[index]['trials'].append(metrics)
            if accepted and rows[index]['selected'] is None:
                rows[index]['selected'] = dict(metrics=metrics, samples=result['samples'])
    selected = [r['selected']['metrics'] for r in rows if r['selected'] is not None]
    report = dict(candidates=len(rows), backend_requests=len(requests)+len(fallback_requests),
                  original_curve_maximum_reproduction_error_m=baseline_error,
                  selected=len(selected), unresolved=len(rows)-len(selected),
                  terminal_only_selected=terminal_only_selected,
                  fallback_selected=len(selected)-terminal_only_selected,
                  experimental_policy=dict(maximum_acceleration_m_s2=args.maximum_acceleration,
                                           maximum_ideal_tilt_deg=args.maximum_ideal_tilt_deg,
                                           terminal_time_scales=[1, 1.5, 2, 2.5, 3],
                                           fallback_approach_time_scales=[1.1, 1.25, 1.5]),
                  selected_maximum_acceleration_m_s2=statistics([r['maximum_acceleration_m_s2'] for r in selected]),
                  selected_maximum_ideal_tilt_deg=statistics([r['maximum_ideal_tilt_deg'] for r in selected]),
                  selected_crossing_ideal_tilt_deg=statistics([r['crossing_ideal_tilt_deg'] for r in selected]),
                  selected_last_piece_duration_s=statistics([r['durations_s'][-1] for r in selected]),
                  selected_crossing_delay_s=statistics([sum(r['selected']['metrics']['durations_s'][:-1]) -
                      sum(m['piece_durations_s'][:-1]) for r, m in zip(rows, messages) if r['selected'] is not None]),
                  selected_original_position_budget_inside=sum(r['position_budget_contacts_inside'] for r in selected),
                  trials_nominal_contact_rejected=sum(not t['nominal_contacts_inside'] for r in rows for t in r['trials'] if not t.get('backend_rejected')),
                  path_clearance_checked=False, crossing_authorized=False,
                  scope='Offline terminal-time search, actual MINCO re-solves at original initial velocity; nominal contact and experimental ideal dynamics only.')
    (args.run / 'retiming_audit.json').write_text(json.dumps(report, indent=2))
    (args.run / 'retiming_audit_frames.json').write_text(json.dumps(rows, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__': main()
