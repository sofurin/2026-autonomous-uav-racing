"""Offline gate-attitude fallback through the actual MINCO backend.

Only a pre-gate waypoint can move, by at most 0.25 m. Source start state,
crossing target, terminal state and uncertainty policy remain unchanged.
An instantaneous thrust target is a search proposal, never a clearance test.
"""
import argparse
import copy
import json
from collections import Counter
from pathlib import Path
import numpy as np

from audit_candidate_dynamics import reconstruct_pieces, statistics
from audit_swept_gate_replay import RecordedGateEnvelopes
from causal_center_candidate_search import refine_center_reference
from compare_enclosed_search_replays import load_run
from retime_candidates import request_from_message, solve_requests
from alignment_gate_candidate_search import alignment_options, assess


def desired_acceleration(gate_up):
    up = np.asarray(gate_up, dtype=float)
    if up.shape != (3,) or not np.all(np.isfinite(up)) or abs(np.linalg.norm(up)-1) > 1e-6:
        raise ValueError('finite unit gate height axis required')
    if up[2] < 0: up = -up
    if up[2] < np.cos(np.deg2rad(15)): return None
    acceleration = 9.81*(up/up[2]-[0, 0, 1])
    return acceleration if np.linalg.norm(acceleration) <= 3 else None


def gate_acceleration(result, durations):
    if len(durations) != 3: raise ValueError('three-piece path with gate at knot two required')
    pieces = reconstruct_pieces(result['samples'], durations)
    acceleration = 2*pieces[2][2]/durations[2]**2
    left = sum(k*(k-1)*pieces[1][k] for k in range(2, 6))/durations[1]**2
    if np.linalg.norm(left-acceleration) > 1e-6:
        raise ValueError('gate acceleration continuity lost')
    return acceleration


def corrected_request(request, normal, acceleration, jacobian, desired):
    normal, acceleration, desired = [np.asarray(x, dtype=float) for x in (normal, acceleration, desired)]
    jacobian = np.asarray(jacobian, dtype=float)
    if (any(x.shape != (3,) for x in (normal, acceleration, desired)) or jacobian.shape != (3, 3) or
            not np.all(np.isfinite(np.r_[normal, acceleration, desired, jacobian.ravel()])) or
            abs(np.linalg.norm(normal)-1) > 1e-6):
        raise ValueError('finite acceleration response and unit normal required')
    if np.linalg.norm(jacobian, 2) < 1e-6 or np.linalg.cond(jacobian) > 1e6: return None
    shift = np.linalg.solve(jacobian, desired-acceleration)
    if np.linalg.norm(shift) > .25: return None
    pre = np.asarray(request['waypoints'][0])+shift
    target = np.asarray(request['waypoints'][1])
    distance = float((np.asarray(request['start'])-target) @ normal)
    lead = float((pre-target) @ normal)
    if not .15 <= lead < distance-.1: return None
    adjusted = copy.deepcopy(request)
    adjusted['waypoints'][0] = pre.tolist()
    return adjusted, shift


def attitude_options(binary, base, context):
    desired = desired_acceleration(context['gate_rotation'][:, 1])
    if desired is None: return [], 0, Counter({'gate_up_outside_policy': 1})
    options = alignment_options(base, context['gate_rotation'][:, 2])
    probes = []
    for option in options:
        probes.append(option['request'])
        for axis in range(3):
            probe = copy.deepcopy(option['request'])
            probe['waypoints'][0][axis] += .01
            probes.append(probe)
    results = solve_requests(binary, probes) if probes else []
    adjusted = []; rejected = Counter()
    for i, option in enumerate(options):
        group = results[4*i:4*i+4]
        if any(r is None for r in group): rejected['backend_probe_rejected'] += 1; continue
        accelerations = [gate_acceleration(r, option['request']['durations']) for r in group]
        jacobian = np.column_stack([(a-accelerations[0])/.01 for a in accelerations[1:]])
        corrected = corrected_request(option['request'], context['gate_rotation'][:, 2], accelerations[0], jacobian, desired)
        if corrected is None: rejected['correction_bounds'] += 1; continue
        request, shift = corrected
        adjusted.append(dict(request=request, gate_knot_indices=[2], desired_acceleration_m_s2=desired.tolist(),
                             pre_waypoint_shift_m=shift.tolist()))
    return adjusted, len(probes), rejected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset_root', type=Path); parser.add_argument('run'); parser.add_argument('binary', type=Path)
    args = parser.parse_args(); run = args.dataset_root/args.run
    prior, sources, previous, _ = load_run(run); policy = prior['policy']
    if (policy['body_dimensions_m'] != [.4, .4, .2] or policy['center_from_imu_m'] != [0, 0, 0] or
            policy['attitude_error_deg'] != 5 or policy['gate_half_thickness_m'] != 0 or
            policy['maximum_acceleration_m_s2'] != 3 or policy['maximum_ideal_tilt_deg'] != 15):
        raise ValueError('same reviewed body/error/dynamics scenario required')
    contexts = RecordedGateEnvelopes(args.dataset_root); rows = []; requests_count = 0; rejections = Counter()
    for key, old in previous.items():
        row = copy.deepcopy(old); row['previously_selected'] = old['selected'] is not None; row['trials'] = []
        if old['selected'] is None and (old['shape'], old['mask']) == (1, 1):
            message = sources[key]
            context = contexts.context_for(message, np.deg2rad(5), 0., directional_normal_error=True)
            constraint = old['source_constraint']
            if constraint is not None:
                if (not 1 <= constraint['samples'] <= 10 or len(constraint['source_frames']) != constraint['samples'] or
                        max(constraint['source_frames']) != key[1] or not 0 <= constraint['oldest_age_s'] <= .3):
                    raise ValueError('bounded causal source evidence required')
                bound = dict(constraint, lower=np.array(constraint['lower']), upper=np.array(constraint['upper']))
                refined = refine_center_reference(message, context, bound)
                if refined is not None: message, context, _ = refined
            context['use_slab_clipped_support'] = True
            options, count, rejected = attitude_options(args.binary, request_from_message(message), context)
            rejections.update(rejected); requests_count += count
            results = solve_requests(args.binary, [o['request'] for o in options]) if options else []
            requests_count += len(options)
            for result, option in zip(results, options):
                if result is None: row['trials'].append(dict(backend_rejected=True)); continue
                residual = float(np.linalg.norm(gate_acceleration(result, option['request']['durations'])-option['desired_acceleration_m_s2']))
                if residual > 1e-6: raise ValueError('actual backend did not attain proposed gate acceleration')
                trial = assess(message, result, option['request']['durations'], [2], context, policy)
                trial['gate_acceleration_residual_m_s2'] = residual
                row['trials'].append(trial)
                if trial.get('envelope', {}).get('status') == 'enclosed':
                    row['selected'] = dict(**trial, **option, samples=result['samples'], source='gate_attitude',
                        checked_gate_center_m=context['gate_center'].tolist(),
                        edge_position_errors_m=context.get('edge_position_errors_m'),
                        normal_position_error_m=context['extra_normal_position_error_m'])
                    break
        if old['selected'] is not None and row['selected'] != old['selected']: raise ValueError('prior selection changed')
        rows.append(row)
        if len(rows)%100 == 0: print(f'checked {len(rows)}, selected {sum(r["selected"] is not None for r in rows)}', flush=True)
    added = [r for r in rows if not r['previously_selected'] and r['selected'] is not None]
    selected = [r for r in rows if r['selected'] is not None]
    if len(selected)-len(added) != prior['selected']: raise ValueError('baseline coverage lost')
    epochs = {}
    for epoch in sorted({r['epoch'] for r in rows}):
        ordered = sorted((sources[(r['epoch'], r['frame'])]['header']['stamp']['sec']*10**9+
            sources[(r['epoch'], r['frame'])]['header']['stamp']['nanosec'], r['frame']) for r in selected if r['epoch'] == epoch)
        epochs[str(epoch)] = dict(selected=len(ordered), first_frame=ordered[0][1] if ordered else None,
            maximum_selected_source_gap_s=max(((b[0]-a[0])*1e-9 for a,b in zip(ordered, ordered[1:])), default=None))
    report = dict(analyzed=len(rows), selected=len(selected), previous_selected=prior['selected'], newly_enclosed=len(added),
        backend_requests=requests_count, proposal_rejections=dict(rejections), by_epoch=epochs,
        added_source_keys=[[r['epoch'], r['frame']] for r in added],
        unresolved_trial_envelope_statuses=dict(Counter(t['envelope']['status'] for r in rows if r['selected'] is None for t in r['trials'] if 'envelope' in t)),
        added_crossing_delay_s=statistics([sum(r['selected']['metrics']['durations_s'][:2])-r['original_durations_s'][0] for r in added]),
        policy=policy, history_policy=prior['history_policy'],
        search_policy=dict(maximum_pre_waypoint_shift_m=.25, minimum_lead_m=.15, acceleration_probe_shift_m=.01,
            desired_thrust='upward nominal gate height axis, zero vertical acceleration', maximum_options_per_source=36),
        path_clearance_checked=False, crossing_authorized=False,
        scope='Offline nominal gate envelope and whole-curve dynamics only; no whole-path or flight clearance.')
    (run/'gate_attitude_search.json').write_text(json.dumps(report, indent=2))
    (run/'gate_attitude_search_frames.json').write_text(json.dumps(rows, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__': main()
