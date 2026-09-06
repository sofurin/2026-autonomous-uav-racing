"""Offline pre-gate alignment fallback with unchanged body/error constraints.

Preserves existing jointly enclosed choices. New paths retain original start
velocity, gate target and stop position; no executable trajectory is published.
"""
import argparse
from collections import Counter
import copy
import json
from pathlib import Path

import numpy as np

from retime_candidates import request_from_message, solve_requests, evaluate, meets_policy
from audit_candidate_dynamics import reconstruct_pieces, statistics
from audit_swept_gate_replay import RecordedGateEnvelopes
from swept_gate_envelope import check_gate_envelope


def alignment_options(base, normal):
    start = np.asarray(base['start'], dtype=float)
    waypoints = np.asarray(base['waypoints'], dtype=float)
    durations = np.asarray(base['durations'], dtype=float)
    normal = np.asarray(normal, dtype=float)
    if (start.shape != (3,) or waypoints.shape != (2, 3) or durations.shape != (2,) or
            normal.shape != (3,) or not np.all(np.isfinite(np.r_[start, waypoints.ravel(), durations, normal])) or
            abs(np.linalg.norm(normal)-1) > 1e-6 or np.any(durations < .25) or np.any(durations > 3)):
        raise ValueError('finite one-gate request and unit normal required')
    target = waypoints[0]
    distance = float((start-target) @ normal)
    options = []
    for lead in (.65, .5, .35):
        if lead >= distance-.1: continue
        pre = target + normal*lead
        before = float(np.linalg.norm(pre-start))
        split = np.array([before, lead]) / (before+lead)
        for approach_scale in (1., 1.25, 1.5, 2.):
            approach = np.maximum(.25, split*durations[0]*approach_scale)
            for terminal_scale in (1.5, 2., 3.):
                times = [*approach.tolist(), float(durations[1]*terminal_scale)]
                if max(times) > 3 or sum(times) > 10: continue
                request = copy.deepcopy(base)
                request['waypoints'] = [pre.tolist(), *copy.deepcopy(base['waypoints'])]
                request['durations'] = times
                options.append(dict(request=request, gate_knot_indices=[2], lead_m=lead))
    # Earliest crossing among this finite family first, then shortest stop time.
    return sorted(options, key=lambda o: (sum(o['request']['durations'][:2]), sum(o['request']['durations'])))


def assess(message, result, durations, indices, context, policy):
    metrics = evaluate(message, result, durations, gate_knot_indices=indices)
    trial = dict(metrics=metrics)
    if meets_policy(metrics, policy['maximum_acceleration_m_s2'], policy['maximum_ideal_tilt_deg']):
        trial['envelope'] = check_gate_envelope(reconstruct_pieces(result['samples'], durations), durations, **context)
    return trial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset_root', type=Path)
    parser.add_argument('run')
    parser.add_argument('binary', type=Path)
    parser.add_argument('--baseline-tag', default='5deg_0m')
    parser.add_argument('--directional-normal-error', action='store_true')
    args = parser.parse_args()
    run = args.dataset_root/args.run
    prior_report = json.loads((run/f'joint_gate_search_{args.baseline_tag}.json').read_text())
    policy = prior_report['policy']
    if (policy['body_dimensions_m'] != [.4, .4, .2] or policy['center_from_imu_m'] != [0, 0, 0] or
            not 0 < policy['maximum_acceleration_m_s2'] < 100 or not 0 < policy['maximum_ideal_tilt_deg'] < 90 or
            not 0 <= policy['attitude_error_deg'] <= 30 or not 0 <= policy['gate_half_thickness_m'] <= .5):
        raise ValueError('matching bounded baseline policy required')
    prior_rows = json.loads((run/f'joint_gate_search_{args.baseline_tag}_frames.json').read_text())
    previous = {(r['epoch'], r['frame']): r for r in prior_rows}
    if len(previous) != len(prior_rows): raise ValueError('duplicate baseline keys')
    previous_alignment = None
    previous_alignment_count = None
    if args.directional_normal_error:
        alignment_rows = json.loads((run/f'alignment_gate_search_{args.baseline_tag}_frames.json').read_text())
        previous_alignment = {(r['epoch'], r['frame']): r['selected'] is not None for r in alignment_rows}
        if len(previous_alignment) != len(alignment_rows): raise ValueError('duplicate alignment reference keys')
        previous_alignment_count = sum(previous_alignment.values())
    messages = [r['message'] for r in json.loads((run/'unified_plan_replay.json').read_text()) if r['message']['status'] == 1]
    if not 1 <= len(messages) <= 2000: raise ValueError('bounded recorded dataset required')
    contexts = RecordedGateEnvelopes(args.dataset_root)
    rows = []; skips = Counter(); requests_count = 0
    for image_index, message in enumerate(messages):
        if len(message['planned_gates']) != 1: raise ValueError('one-gate recorded dataset required')
        gate = message['planned_gates'][0]
        if gate['source_mask'] == 3:
            skips['merged_opening'] += 1; continue
        key = (message['target_epoch'], message['source_frame_index'])
        old = previous.pop(key)
        base = request_from_message(message)
        context = contexts.context_for(message, np.deg2rad(policy['attitude_error_deg']), policy['gate_half_thickness_m'],
                                       directional_normal_error=args.directional_normal_error)
        selected = None; trials = []; reason = None
        if old['selected'] is not None:
            # Revalidate retained samples against the current source geometry.
            result = dict(samples=old['selected']['samples'])
            times = old['selected']['metrics']['durations_s']
            if (np.linalg.norm(np.asarray(result['samples'][0])-base['start']) > 1e-7 or
                    np.linalg.norm(np.asarray(result['samples'][-1])-base['waypoints'][-1]) > 1e-7):
                raise ValueError('retained endpoints changed')
            pieces = reconstruct_pieces(result['samples'], times)
            if np.linalg.norm(pieces[0][1]/times[0]-base['velocity']) > 1e-7:
                raise ValueError('retained initial velocity changed')
            trial = assess(message, result, times, [1], context, policy)
            if trial.get('envelope', {}).get('status') != 'enclosed':
                raise ValueError('baseline enclosed choice no longer passes')
            selected = dict(**trial, samples=result['samples'], gate_knot_indices=[1], source='retained')
        else:
            options = alignment_options(base, context['gate_rotation'][:, 2])
            if not options: reason = 'insufficient_forward_distance'
            solved = solve_requests(args.binary, [o['request'] for o in options]) if options else []
            requests_count += len(options)
            for result, option in zip(solved, options):
                if result is None:
                    trials.append(dict(backend_rejected=True)); continue
                trial = assess(message, result, option['request']['durations'], option['gate_knot_indices'], context, policy)
                trial['lead_m'] = option['lead_m']
                trials.append(trial)
                if trial.get('envelope', {}).get('status') == 'enclosed':
                    selected = dict(**trial, samples=result['samples'], gate_knot_indices=option['gate_knot_indices'],
                                    request=option['request'], source='pre_gate_alignment')
                    break
        if previous_alignment is not None and previous_alignment.pop(key) and selected is None:
            raise ValueError('directional search lost a previous alignment enclosure')
        rows.append(dict(epoch=key[0], frame=key[1], shape=gate['shape'], mask=gate['source_mask'],
                         selected=selected, trials=trials, search_skip_reason=reason,
                         original_durations_s=base['durations']))
        if image_index % 100 == 0:
            print(f'checked {image_index+1}/{len(messages)}, selected {sum(r["selected"] is not None for r in rows)}', flush=True)
    if previous: raise ValueError('unmatched baseline rows')
    if previous_alignment: raise ValueError('unmatched previous alignment rows')
    selected = [r for r in rows if r['selected'] is not None]
    added = [r for r in selected if r['selected']['source'] == 'pre_gate_alignment']
    retained = len(selected)-len(added)
    if retained != prior_report['selected']: raise ValueError('baseline selection count mismatch')
    report = dict(source_candidates=len(messages), analyzed=len(rows), skipped=dict(skips),
                  backend_requests=requests_count, selected=len(selected), retained=retained, newly_enclosed=len(added),
                  unresolved=len(rows)-len(selected),
                  by_source={f'{s}_{m}': dict(count=sum((r['shape'], r['mask']) == (s, m) for r in rows),
                      selected=sum((r['shape'], r['mask']) == (s, m) for r in selected),
                      added=sum((r['shape'], r['mask']) == (s, m) for r in added))
                      for s, m in sorted({(r['shape'], r['mask']) for r in rows})},
                  added_crossing_delay_s=statistics([sum(r['selected']['metrics']['durations_s'][:2])-r['original_durations_s'][0] for r in added]),
                  added_maximum_acceleration_m_s2=statistics([r['selected']['metrics']['maximum_acceleration_m_s2'] for r in added]),
                  added_maximum_ideal_tilt_deg=statistics([r['selected']['metrics']['maximum_ideal_tilt_deg'] for r in added]),
                  unresolved_trial_envelope_statuses=dict(Counter(t['envelope']['status'] for r in rows if r['selected'] is None for t in r['trials'] if 'envelope' in t)),
                  search_skip_reasons=dict(Counter(r['search_skip_reason'] for r in rows if r['search_skip_reason'])),
                  policy=policy, alignment_search=dict(lead_distances_m=[.65, .5, .35], approach_scales=[1, 1.25, 1.5, 2],
                      terminal_scales=[1.5, 2, 3], minimum_piece_duration_s=.25, maximum_trials_per_source=36,
                      order='crossing time, then total duration; preserve existing enclosed candidates'),
                  directional_normal_error=args.directional_normal_error,
                  previous_alignment_enclosed=previous_alignment_count,
                  added_over_previous_alignment=len(selected)-previous_alignment_count if previous_alignment_count is not None else None,
                  path_clearance_checked=False, crossing_authorized=False,
                  scope='Offline single-gate pre-alignment fallback; whole-body gate envelope under the unchanged baseline assumptions, not full-path clearance.')
    prefix = 'directional_normal_alignment_gate_search' if args.directional_normal_error else 'alignment_gate_search'
    (run/f'{prefix}_{args.baseline_tag}.json').write_text(json.dumps(report, indent=2))
    (run/f'{prefix}_{args.baseline_tag}_frames.json').write_text(json.dumps(rows, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__': main()
