"""Separate measured body dimensions from discretionary padding on fixed paths.

Counterfactual offline accounting, not a new flight clearance policy. Gate,
tracking, safety, pose and attitude error inputs are identical in every variant.
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

from audit_swept_gate_replay import RecordedGateEnvelopes
from audit_candidate_dynamics import reconstruct_pieces, statistics
from retime_candidates import evaluate, meets_policy
from swept_gate_envelope import check_gate_envelope


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset_root', type=Path)
    parser.add_argument('run')
    parser.add_argument('--directional-normal-error', action='store_true',
                        help='Use the same rotation bound projected onto the nominal plane normal; keep edge budgets unchanged')
    args = parser.parse_args()
    run = args.dataset_root/args.run
    baseline = json.loads((run/'alignment_gate_search_5deg_0m.json').read_text())
    policy = baseline['policy']
    if (policy['body_dimensions_m'] != [.4, .4, .2] or policy['attitude_error_deg'] != 5 or
            policy['gate_half_thickness_m'] != 0 or policy['center_from_imu_m'] != [0, 0, 0]):
        raise ValueError('reviewed baseline assumptions required')
    choices = {(r['epoch'], r['frame']): r for r in json.loads((run/'alignment_gate_search_5deg_0m_frames.json').read_text())}
    retimed = {(r['epoch'], r['frame']): r for r in json.loads((run/'retiming_audit_frames.json').read_text())}
    messages = [r['message'] for r in json.loads((run/'unified_plan_replay.json').read_text()) if r['message']['status'] == 1]
    if not 1 <= len(messages) <= 2000: raise ValueError('bounded replay required')
    contexts = RecordedGateEnvelopes(args.dataset_root)
    reference = None
    if args.directional_normal_error:
        reference_rows = json.loads((run/'body_padding_audit_frames.json').read_text())
        reference = {(r['epoch'], r['frame']): r for r in reference_rows}
        if len(reference) != len(reference_rows): raise ValueError('duplicate comparison keys')
    variants = dict(previous_padding=[.035, .035, .025], physical_height_only=[.035, .035, 0.], measured_body_only=[0., 0., 0.])
    measured = [.33, .33, .15]
    rows = []; skipped = Counter()
    for i, message in enumerate(messages):
        if len(message['planned_gates']) != 1: raise ValueError('one-gate replay required')
        gate = message['planned_gates'][0]
        if gate['source_mask'] == 3:
            skipped['merged_opening'] += 1; continue
        key = (message['target_epoch'], message['source_frame_index'])
        old = choices.pop(key)['selected']
        selected = old if old is not None else retimed[key]['selected']
        if selected is None: raise ValueError('fixed comparison path missing')
        durations = selected['metrics']['durations_s']
        indices = selected.get('gate_knot_indices', [1])
        metrics = evaluate(message, selected, durations, gate_knot_indices=indices)
        if not meets_policy(metrics, policy['maximum_acceleration_m_s2'], policy['maximum_ideal_tilt_deg']):
            raise ValueError('fixed comparison path no longer satisfies dynamics')
        pieces = reconstruct_pieces(selected['samples'], durations)
        context = contexts.context_for(message, np.deg2rad(5), 0., directional_normal_error=args.directional_normal_error)
        results = {name: check_gate_envelope(pieces, durations, **context,
                       body_dimensions_m=measured, body_padding_m=padding) for name, padding in variants.items()}
        before = results['previous_padding']['status'] == 'enclosed'
        if not args.directional_normal_error and before != (old is not None):
            raise ValueError('expanded-body baseline changed')
        if args.directional_normal_error:
            reference_row = reference.pop(key)
            for name in variants:
                if reference_row['variants'][name]['status'] == 'enclosed' and results[name]['status'] != 'enclosed':
                    raise ValueError('directional bound lost a previously enclosed fixed path')
        for name in ('physical_height_only', 'measured_body_only'):
            if before and results[name]['status'] != 'enclosed': raise ValueError('retained enclosure lost')
        rows.append(dict(epoch=key[0], frame=key[1], shape=gate['shape'], mask=gate['source_mask'],
                         path_source='alignment_selection' if old else 'retiming_selection', gate_knot_indices=indices,
                         extra_position_error_per_side_m=context['extra_position_error_m'],
                         extra_normal_position_error_m=context.get('extra_normal_position_error_m', context['extra_position_error_m']),
                         opening_height_after_extra_m=float(np.ptp(context['opening_polygon'][:, 1])-2*context['extra_position_error_m'])
                             if gate['shape'] == 1 else None,
                         variants=results))
        if i % 100 == 0: print(f'checked {i+1}/{len(messages)}', flush=True)
    if choices: raise ValueError('unmatched alignment baseline rows')
    if reference: raise ValueError('unmatched fixed-path reference rows')

    def summarize(items):
        return dict(count=len(items), variants={name: dict(statuses=dict(Counter(r['variants'][name]['status'] for r in items)),
                    enclosed=sum(r['variants'][name]['status'] == 'enclosed' for r in items)) for name in variants})

    full = [r for r in rows if (r['shape'], r['mask']) == (1, 1)]
    report = dict(source_candidates=len(messages), skipped=dict(skipped), combined=summarize(rows),
                  by_source={f'{s}_{m}': summarize([r for r in rows if (r['shape'], r['mask']) == (s, m)])
                      for s, m in sorted({(r['shape'], r['mask']) for r in rows})},
                  full_rectangle_extra_position_per_side_m=statistics([r['extra_position_error_per_side_m'] for r in full]),
                  full_rectangle_height_after_extra_m=statistics([r['opening_height_after_extra_m'] for r in full]),
                  measured_body_dimensions_m=measured,
                  variants={name: dict(body_padding_per_side_m=padding, effective_box_dimensions_m=(np.array(measured)+2*np.array(padding)).tolist())
                      for name, padding in variants.items()},
                  unchanged_baseline_policy=policy, paths_held_fixed=True,
                  directional_normal_error=args.directional_normal_error,
                  normal_error_reduction_m=statistics([r['extra_position_error_per_side_m']-r['extra_normal_position_error_m'] for r in rows]),
                  normal_error_reduction_by_source={f'{s}_{m}': statistics([r['extra_position_error_per_side_m']-r['extra_normal_position_error_m']
                      for r in rows if (r['shape'], r['mask']) == (s, m)]) for s, m in sorted({(r['shape'], r['mask']) for r in rows})},
                  path_clearance_checked=False, crossing_authorized=False,
                  scope='Padding sensitivity on fixed offline paths; reduced-padding variants are diagnostic, not adopted flight parameters.')
    if not args.directional_normal_error and report['combined']['variants']['previous_padding']['enclosed'] != baseline['selected']:
        raise ValueError('baseline count changed')
    tag = 'directional_normal_body_padding_audit' if args.directional_normal_error else 'body_padding_audit'
    (run/f'{tag}.json').write_text(json.dumps(report, indent=2))
    (run/f'{tag}_frames.json').write_text(json.dumps(rows, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__': main()
