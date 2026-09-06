"""Offline time selection jointly requiring dynamics and whole-body envelope.

All limits/model errors are explicit experimental assumptions. No publisher,
flight authorization or executable trajectory identity is produced.
"""
import argparse
from collections import Counter
import copy
import json
from pathlib import Path

import numpy as np

from retime_candidates import request_from_message, solve_requests, evaluate, meets_policy
from audit_candidate_dynamics import reconstruct_pieces, statistics
from audit_passage_curve import xyz
from audit_swept_gate_replay import RecordedGateEnvelopes
from swept_gate_envelope import check_gate_envelope


def choose_joint_trial(trials, maximum_acceleration, maximum_tilt):
    for index, trial in enumerate(trials):
        if (not trial.get('backend_rejected') and
                meets_policy(trial['metrics'], maximum_acceleration, maximum_tilt) and
                trial.get('envelope', {}).get('status') == 'enclosed'):
            return index
    return None


def time_options(durations):
    base = np.asarray(durations, dtype=float)
    if base.ndim != 1 or not 2 <= len(base) <= 4 or not np.all(np.isfinite(base)) or np.any(base < .25) or np.any(base > 3) or sum(base) > 10:
        raise ValueError('bounded original unified durations required')
    groups = [[], []]
    for approach in (1., 1.1, 1.25, 1.5):
        for terminal in (1., 1.5, 2., 2.5, 3.):
            values = [float(t*approach) for t in base[:-1]] + [float(base[-1]*terminal)]
            if max(values) <= 3 and sum(values) <= 10:
                groups[int(approach != 1)].append(values)
    return groups


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset_root', type=Path)
    parser.add_argument('run')
    parser.add_argument('binary', type=Path)
    parser.add_argument('--maximum-acceleration', type=float, required=True)
    parser.add_argument('--maximum-ideal-tilt-deg', type=float, required=True)
    parser.add_argument('--attitude-error-deg', type=float, required=True)
    parser.add_argument('--gate-half-thickness-m', type=float, required=True)
    args = parser.parse_args()
    if (not np.isfinite(args.maximum_acceleration) or args.maximum_acceleration <= 0 or
            not 0 < args.maximum_ideal_tilt_deg < 90 or not 0 <= args.attitude_error_deg <= 30 or
            not 0 <= args.gate_half_thickness_m <= .5):
        raise ValueError('explicit bounded experimental assumptions required')
    run = args.dataset_root/args.run
    tag = f'{args.attitude_error_deg:g}deg_{args.gate_half_thickness_m:g}m'
    posthoc = {(r['epoch'], r['frame']): r for r in json.loads((run/f'swept_gate_{tag}_frames.json').read_text())}
    previous_policy = json.loads((run/'retiming_audit.json').read_text())['experimental_policy']
    same_policy = (previous_policy['maximum_acceleration_m_s2'] == args.maximum_acceleration and
                   previous_policy['maximum_ideal_tilt_deg'] == args.maximum_ideal_tilt_deg)
    messages = [r['message'] for r in json.loads((run/'unified_plan_replay.json').read_text()) if r['message']['status'] == 1]
    if not messages or len(messages) > 2000: raise ValueError('bounded recorded dataset required')
    contexts = RecordedGateEnvelopes(args.dataset_root)
    rows = []; skipped = Counter(); count_requests = 0; reproduction_error = 0.
    for image_index, message in enumerate(messages):
        if len(message['planned_gates']) != 1: raise ValueError('one-gate recorded dataset required')
        gate = message['planned_gates'][0]
        if gate['source_mask'] == 3:
            skipped['merged_opening'] += 1; continue
        key = (message['target_epoch'], message['source_frame_index'])
        context = contexts.context_for(message, np.deg2rad(args.attitude_error_deg), args.gate_half_thickness_m)
        base = request_from_message(message); trials = []; selected = None
        for stage, options in enumerate(time_options(base['durations'])):
            if not options: continue
            requests = []
            for durations in options:
                request = copy.deepcopy(base); request['durations'] = durations; requests.append(request)
            solved = solve_requests(args.binary, requests); count_requests += len(requests)
            for index, (result, durations) in enumerate(zip(solved, options)):
                if result is None:
                    if stage == 0 and index == 0: raise ValueError('original backend candidate lost')
                    trials.append(dict(backend_rejected=True)); continue
                if stage == 0 and index == 0:
                    error = float(np.max(np.linalg.norm(np.array(result['samples'])-
                        np.array([xyz(p) for p in message['trajectory_samples']]), axis=1)))
                    reproduction_error = max(reproduction_error, error)
                    if error > 1e-6: raise ValueError('original backend curve mismatch')
                metrics = evaluate(message, result, durations)
                trial = dict(metrics=metrics, stage=stage)
                if meets_policy(metrics, args.maximum_acceleration, args.maximum_ideal_tilt_deg):
                    pieces = reconstruct_pieces(result['samples'], durations)
                    trial['envelope'] = check_gate_envelope(pieces, durations, **context)
                trials.append(trial)
                chosen = choose_joint_trial(trials, args.maximum_acceleration, args.maximum_ideal_tilt_deg)
                if chosen is not None:
                    if chosen != len(trials)-1: raise ValueError('selection order invariant failed')
                    selected = dict(trial=chosen, stage=stage, metrics=metrics,
                                    envelope=trial['envelope'], samples=result['samples'])
                    break
            if selected is not None: break
        before = posthoc[key]['variants']['retimed']['status'] == 'enclosed'
        if same_policy and before and selected is None:
            raise ValueError('previously enclosed candidate lost under matching policy')
        necessary_size_failed = False
        if gate['shape'] == 1:
            # Every projection of a 0.4 x 0.4 x 0.2 box spans at least 0.2 m.
            # This is a necessary condition only, reported without pruning trials.
            widths = np.ptp(context['opening_polygon'], axis=0)-2*context['extra_position_error_m']
            necessary_size_failed = bool(np.any(widths <= .2))
        rows.append(dict(epoch=key[0], frame=key[1], shape=gate['shape'], mask=gate['source_mask'],
                         previously_enclosed=before, selected=selected, trials=trials,
                         rectangle_necessary_size_failed=necessary_size_failed,
                         original_durations_s=base['durations']))
        if image_index % 100 == 0:
            print(f'checked {image_index+1}/{len(messages)}, selected {sum(r["selected"] is not None for r in rows)}', flush=True)
    selected = [r for r in rows if r['selected'] is not None]
    unresolved = [r for r in rows if r['selected'] is None]
    report = dict(source_candidates=len(messages), analyzed=len(rows), skipped=dict(skipped),
                  backend_requests=count_requests, original_curve_maximum_reproduction_error_m=reproduction_error,
                  selected=len(selected), unresolved=len(unresolved), previous_posthoc_enclosed=sum(r['previously_enclosed'] for r in rows),
                  newly_enclosed=sum(not r['previously_enclosed'] for r in selected), matching_previous_dynamics_policy=same_policy,
                  terminal_only_selected=sum(r['selected']['stage'] == 0 for r in selected),
                  selected_crossing_delay_s=statistics([sum(r['selected']['metrics']['durations_s'][:-1])-sum(r['original_durations_s'][:-1]) for r in selected]),
                  selected_maximum_acceleration_m_s2=statistics([r['selected']['metrics']['maximum_acceleration_m_s2'] for r in selected]),
                  selected_maximum_ideal_tilt_deg=statistics([r['selected']['metrics']['maximum_ideal_tilt_deg'] for r in selected]),
                  by_source={f'{shape}_{mask}': dict(count=sum((r['shape'], r['mask']) == (shape, mask) for r in rows),
                      selected=sum((r['shape'], r['mask']) == (shape, mask) for r in selected))
                      for shape, mask in sorted({(r['shape'], r['mask']) for r in rows})},
                  unresolved_rectangle_necessary_size_failed=sum(r['rectangle_necessary_size_failed'] for r in unresolved),
                  unresolved_trial_envelope_statuses=dict(Counter(t['envelope']['status'] for r in unresolved for t in r['trials'] if 'envelope' in t)),
                  policy=dict(maximum_acceleration_m_s2=args.maximum_acceleration, maximum_ideal_tilt_deg=args.maximum_ideal_tilt_deg,
                              attitude_error_deg=args.attitude_error_deg, gate_half_thickness_m=args.gate_half_thickness_m,
                              body_dimensions_m=[.4, .4, .2], center_from_imu_m=[0, 0, 0],
                              time_search='terminal [1,1.5,2,2.5,3], then approach [1.1,1.25,1.5]'),
                  path_clearance_checked=False, crossing_authorized=False,
                  scope='Joint conditional whole-body/dynamics time search with fixed waypoints. Numerical model assumptions are not calibrated flight clearance.')
    (run/f'joint_gate_search_{tag}.json').write_text(json.dumps(report, indent=2))
    (run/f'joint_gate_search_{tag}_frames.json').write_text(json.dumps(rows, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__': main()
