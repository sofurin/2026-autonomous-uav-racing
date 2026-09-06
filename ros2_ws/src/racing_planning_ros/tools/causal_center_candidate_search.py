"""Offline full-rectangle fallback using bounded past center constraints.

Static gate and correct existing association are conditional assumptions. Source
error bounds are not reduced. Intersection-derived references are detached from
raw detections and executable trajectory identities.
"""
import argparse
from collections import Counter
import copy
import json
from pathlib import Path

import numpy as np

from causal_center_history import CenterHistory
from audit_swept_gate_replay import RecordedGateEnvelopes
from audit_candidate_dynamics import statistics
from audit_passage_curve import xyz
from alignment_gate_candidate_search import alignment_options, assess
from joint_gate_candidate_search import time_options
from retime_candidates import request_from_message, solve_requests


def refine_center_reference(message, context, constraint):
    lower = constraint['lower'].copy(); upper = constraint['upper'].copy()
    normal_error = context.get('extra_normal_position_error_m', context['extra_position_error_m'])
    lower[2] = max(lower[2], -normal_error); upper[2] = min(upper[2], normal_error)
    if np.any(lower > upper): return None
    half = (upper-lower)/2
    shift = context['gate_rotation'] @ np.r_[(lower[:2]+upper[:2])/2, 0.]
    refined = copy.deepcopy(message); geometry = copy.deepcopy(context)
    gate = refined['planned_gates'][0]
    point = lambda p: dict(zip('xyz', p.tolist()))
    gate['plane_pose']['position'] = point(xyz(gate['plane_pose']['position'])+shift)
    gate['crossing_target'] = point(xyz(gate['crossing_target'])+shift)
    gate['nominal_region'] = [point(xyz(p)+shift) for p in gate['nominal_region']]
    refined['terminal_position'] = point(xyz(refined['terminal_position'])+shift)
    refined['trajectory_content_id_sha256'] = ''
    geometry['gate_center'] = geometry['gate_center']+shift
    polygon = geometry['opening_polygon']; edges = np.roll(polygon, -1, axis=0)-polygon
    normals = np.column_stack([-edges[:, 1], edges[:, 0]])/np.linalg.norm(edges, axis=1)[:, None]
    geometry['edge_position_errors_m'] = (abs(normals) @ half[:2]).tolist()
    geometry['extra_normal_position_error_m'] = float(max(abs(lower[2]), abs(upper[2])))
    # A detached diagnostic scalar remains a valid bounding sphere about the new
    # reference. The whole-body check uses the tighter per-edge intervals above.
    gate['center_error_m'] = float(np.linalg.norm(np.r_[half[:2], geometry['extra_normal_position_error_m']]))
    return refined, geometry, shift


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset_root', type=Path); parser.add_argument('run'); parser.add_argument('binary', type=Path)
    args = parser.parse_args(); run = args.dataset_root/args.run
    baseline_report = json.loads((run/'directional_normal_alignment_gate_search_5deg_0m.json').read_text())
    policy = baseline_report['policy']
    if (policy['body_dimensions_m'] != [.4, .4, .2] or policy['center_from_imu_m'] != [0, 0, 0] or
            policy['attitude_error_deg'] != 5 or policy['gate_half_thickness_m'] != 0 or
            policy['maximum_acceleration_m_s2'] != 3 or policy['maximum_ideal_tilt_deg'] != 15):
        raise ValueError('matching reviewed directional-normal baseline required')
    baseline_rows = json.loads((run/'directional_normal_alignment_gate_search_5deg_0m_frames.json').read_text())
    previous = {(r['epoch'], r['frame']): r for r in baseline_rows}
    if len(previous) != len(baseline_rows): raise ValueError('duplicate baseline keys')
    entries = json.loads((run/'unified_plan_replay.json').read_text())
    if not 1 <= len(entries) <= 100000 or sum(e['message']['status'] == 1 for e in entries) > 2000:
        raise ValueError('bounded replay and candidate count required')
    contexts = RecordedGateEnvelopes(args.dataset_root); history = CenterHistory()
    rows = []; skips = Counter(); count_requests = 0
    for entry in entries:
        message = entry['message']
        if not history.consume_status(message['status']): continue
        if len(message['planned_gates']) != 1: raise ValueError('one-gate recorded source required')
        gate = message['planned_gates'][0]; key = (message['target_epoch'], message['source_frame_index'])
        if gate['source_mask'] == 3:
            history.samples = []; skips['merged_opening'] += 1; continue
        old = previous.pop(key); selected = copy.deepcopy(old['selected']); trials = []; constraint = None; shift = None
        base = request_from_message(message)
        if (gate['shape'], gate['source_mask']) != (1, 1):
            history.samples = []
        else:
            context = contexts.context_for(message, np.deg2rad(5), 0., directional_normal_error=True)
            stamp = message['header']['stamp']['sec']*10**9+message['header']['stamp']['nanosec']
            constraint = history.observe((key[0], gate['track_id'], gate['model_key']), stamp, key[1],
                                         context['gate_center'], gate['center_error_m'], context['gate_rotation'])
            if constraint is None:
                skips['conflicting_constraints'] += 1
            elif selected is None and constraint['samples'] >= 2:
                refinement = refine_center_reference(message, context, constraint)
                if refinement is None:
                    skips['normal_constraint_conflict'] += 1; history.samples = []
                else:
                    refined, geometry, shift = refinement
                    refined_base = request_from_message(refined)
                    times = [t for group in time_options(base['durations']) for t in group]
                    options = []
                    for duration in sorted(times, key=lambda t:(t[0], sum(t))):
                        request = copy.deepcopy(refined_base); request['durations'] = duration
                        options.append(dict(request=request, gate_knot_indices=[1], stage='time'))
                    aligned = alignment_options(refined_base, geometry['gate_rotation'][:, 2])
                    for option in aligned: option['stage'] = 'alignment'
                    # Same finite time/path families as earlier tools, now about
                    # the common in-plane reference. Earliest crossing first.
                    options += aligned
                    options.sort(key=lambda o:(sum(o['request']['durations'][:o['gate_knot_indices'][0]]), sum(o['request']['durations'])))
                    solved = solve_requests(args.binary, [o['request'] for o in options]); count_requests += len(options)
                    for result, option in zip(solved, options):
                        if result is None:
                            trials.append(dict(backend_rejected=True)); continue
                        trial = assess(refined, result, option['request']['durations'], option['gate_knot_indices'], geometry, policy)
                        trial['stage'] = option['stage']; trials.append(trial)
                        if trial.get('envelope', {}).get('status') == 'enclosed':
                            selected = dict(**trial, samples=result['samples'], request=option['request'], gate_knot_indices=option['gate_knot_indices'],
                                source='causal_center_constraints', center_reference_kind='projected_constraint_midpoint',
                                edge_position_errors_m=geometry['edge_position_errors_m'],
                                normal_position_error_m=geometry['extra_normal_position_error_m'], center_shift_world_m=shift.tolist())
                            break
        if old['selected'] is not None and selected != old['selected']: raise ValueError('baseline selection modified')
        rows.append(dict(epoch=key[0], frame=key[1], shape=gate['shape'], mask=gate['source_mask'],
                         previously_selected=old['selected'] is not None, selected=selected, trials=trials,
                         source_constraint=None if constraint is None else {k:v.tolist() if isinstance(v, np.ndarray) else v for k,v in constraint.items()},
                         original_durations_s=base['durations']))
        if len(rows) % 100 == 0: print(f'checked {len(rows)}, selected {sum(r["selected"] is not None for r in rows)}', flush=True)
    if previous: raise ValueError('unmatched baseline rows')
    selected = [r for r in rows if r['selected'] is not None]; added = [r for r in selected if not r['previously_selected']]
    if len(selected)-len(added) != baseline_report['selected']: raise ValueError('baseline coverage changed')
    report = dict(analyzed=len(rows), selected=len(selected), previous_selected=baseline_report['selected'], newly_enclosed=len(added),
                  backend_requests=count_requests, skips=dict(skips),
                  by_source={f'{s}_{m}':dict(count=sum((r['shape'],r['mask'])==(s,m) for r in rows),
                      selected=sum((r['shape'],r['mask'])==(s,m) for r in selected)) for s,m in sorted({(r['shape'],r['mask']) for r in rows})},
                  added_crossing_delay_s=statistics([sum(r['selected']['metrics']['durations_s'][:r['selected']['gate_knot_indices'][0]])-r['original_durations_s'][0] for r in added]),
                  added_reference_shift_m=statistics([np.linalg.norm(r['selected']['center_shift_world_m']) for r in added]),
                  added_source_count=statistics([r['source_constraint']['samples'] for r in added]),
                  policy=policy, history_policy=dict(maximum_age_s=.3, maximum_samples=10, reset_statuses=[0, 3, 4, 5, 8, 9],
                      missing_status_without_output_or_refresh=2,
                      pending_statuses_without_refresh=[6, 7],
                      assumptions=['static gate center over window', 'correct existing epoch/track/model association', 'all source center bounds hold']),
                  path_clearance_checked=False, crossing_authorized=False,
                  scope='Offline causal projection-constraint fallback for full rectangles; no averaging confidence, no source bound reduction, not a measured calibration or execution authority.')
    (run/'causal_center_search.json').write_text(json.dumps(report, indent=2))
    (run/'causal_center_search_frames.json').write_text(json.dumps(rows, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__': main()
