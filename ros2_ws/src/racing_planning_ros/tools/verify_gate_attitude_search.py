"""Independent dense section checks for newly selected offline attitude paths.

Clips the twelve box edges against the normal slab, without the interval
checker's mixed-direction support calculation. Finite pose/time samples are
verification evidence, not an uncertainty certificate or flight authority.
"""
import argparse
import itertools
import json
from pathlib import Path
import numpy as np
from numpy.polynomial import polynomial as poly
from scipy.spatial.transform import Rotation

from audit_swept_gate_replay import RecordedGateEnvelopes
from audit_candidate_dynamics import reconstruct_pieces
from compare_enclosed_search_replays import load_run
from causal_center_candidate_search import refine_center_reference
from retime_candidates import request_from_message, solve_requests, evaluate, meets_policy
from swept_gate_envelope import ideal_rotation, lower_support, check_gate_envelope


SIGNS = np.array(list(itertools.product([-1, 1], repeat=3)))
BOX_EDGES = [(i, j) for i in range(8) for j in range(i+1, 8) if np.count_nonzero(SIGNS[i]-SIGNS[j]) == 1]


def clipped_vertices(corners, padding):
    vertices = [p for p in corners if abs(p[2]) <= padding]
    for i, j in BOX_EDGES:
        a, b = corners[i], corners[j]
        if abs(b[2]-a[2]) < 1e-14: continue
        for z in (-padding, padding):
            fraction = (z-a[2])/(b[2]-a[2])
            if 0 <= fraction <= 1: vertices.append(a+fraction*(b-a))
    return np.array(vertices).reshape(-1, 3)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset_root', type=Path); parser.add_argument('run'); parser.add_argument('binary', type=Path)
    parser.add_argument('--stage', choices=['attitude', 'transit', 'transit_refined'], default='attitude')
    args = parser.parse_args(); run = args.dataset_root/args.run
    _, sources, previous, _ = load_run(run)
    if args.stage != 'attitude':
        previous_stage = 'transit' if args.stage == 'transit_refined' else 'attitude'
        previous = {(r['epoch'], r['frame']): r for r in json.loads((run/f'gate_{previous_stage}_search_frames.json').read_text())}
    search_report = json.loads((run/f'gate_{args.stage}_search.json').read_text())
    rows = json.loads((run/f'gate_{args.stage}_search_frames.json').read_text())
    if {(r['epoch'], r['frame']) for r in rows} != set(previous): raise ValueError('source set changed')
    added = []; alternatives = []
    for row in rows:
        old = previous[(row['epoch'], row['frame'])]
        if old['selected'] is not None:
            if row['selected'] != old['selected']: raise ValueError('prior choice changed')
        elif row['selected'] is not None: added.append(row)
        if args.stage != 'attitude' and row['alternative_selected'] is not None:
            if old['selected'] is None: raise ValueError('alternative requires retained selection')
            alternatives.append(dict(row, selected=row['alternative_selected'], verification_kind='alternative'))
    if (len(added) != search_report['newly_enclosed'] or
            sum(r['selected'] is not None for r in rows) != search_report['selected']):
        raise ValueError('saved selection counts inconsistent')
    contexts = RecordedGateEnvelopes(args.dataset_root); verified = []
    # Axes and diagonals sample the entire 5-degree boundary in 26 directions.
    directions = np.array([v for v in itertools.product([-1, 0, 1], repeat=3) if any(v)], dtype=float)
    directions /= np.linalg.norm(directions, axis=1)[:, None]
    rotations = [np.eye(3), *Rotation.from_rotvec(directions*np.deg2rad(5)).as_matrix()]
    for row in [*added, *alternatives]:
        key = row['epoch'], row['frame']; message = sources[key]; selected = row['selected']
        context = contexts.context_for(message, np.deg2rad(5), 0., directional_normal_error=True)
        constraint = row['source_constraint']
        if constraint is not None:
            bound = dict(constraint, lower=np.array(constraint['lower']), upper=np.array(constraint['upper']))
            refined = refine_center_reference(message, context, bound)
            if refined is not None: message, context, _ = refined
        if (not np.allclose(context['gate_center'], selected['checked_gate_center_m'], atol=1e-10, rtol=0) or
                context.get('edge_position_errors_m') != selected['edge_position_errors_m'] or
                context['extra_normal_position_error_m'] != selected['normal_position_error_m']):
            raise ValueError('saved geometry does not match causal source reconstruction')
        request = selected['request']; base = request_from_message(message)
        if (not np.allclose(request['start'], base['start'], atol=1e-10, rtol=0) or
                not np.allclose(request['velocity'], base['velocity'], atol=1e-10, rtol=0) or
                len(request['waypoints']) != (3 if args.stage == 'attitude' else 4) or
                not np.allclose([request['waypoints'][1], request['waypoints'][-1]], base['waypoints'], atol=1e-10, rtol=0)):
            raise ValueError('source start, gate or terminal state changed')
        if args.stage != 'attitude':
            shifts = np.asarray(selected['pre_post_waypoint_shifts_m'])
            points = np.asarray(request['waypoints']); normal = context['gate_rotation'][:, 2]
            if shifts.shape != (2, 3) or np.max(np.linalg.norm(shifts, axis=1)) > .25:
                raise ValueError('total waypoint shift exceeds the original bound')
            original = points[[0, 2]]-shifts
            lead = float((original[0]-points[1]) @ normal)
            if (min(abs(lead-np.array([.65, .5, .35]))) > 1e-8 or
                    np.linalg.norm(original[0]-points[1]-lead*normal) > 1e-8 or
                    not np.allclose(original[1], (points[1]+points[3])/2, atol=1e-8, rtol=0) or
                    not .15 <= (points[0]-points[1]) @ normal < (np.asarray(base['start'])-points[1]) @ normal-.1 or
                    not .1 <= (points[1]-points[2]) @ normal < (points[1]-points[3]) @ normal-.1):
                raise ValueError('pre/post waypoint construction or gate-side bounds changed')
        result = solve_requests(args.binary, [request])[0]
        if result is None or not np.allclose(result['samples'], selected['samples'], atol=1e-10, rtol=0):
            raise ValueError('backend reproduction failed')
        metrics = evaluate(message, result, request['durations'], gate_knot_indices=[2])
        if not meets_policy(metrics, 3., 15.) or metrics != selected['metrics']:
            raise ValueError('saved whole-curve dynamics do not reproduce')
        if args.stage != 'attitude':
            from gate_transit_candidate_search import gate_derivatives
            if np.max(abs(gate_derivatives(result, request['durations'])-selected['desired_gate_derivatives'])) > 1e-6:
                raise ValueError('saved gate velocity/acceleration do not reproduce')
        polygon = context['opening_polygon']; edges = np.roll(polygon, -1, axis=0)-polygon
        normals = np.c_[-edges[:, 1], edges[:, 0]]/np.linalg.norm(edges, axis=1)[:, None]
        if np.sum(polygon[:, 0]*np.roll(polygon[:, 1], -1)-polygon[:, 1]*np.roll(polygon[:, 0], -1)) < 0: normals = -normals
        bounds = np.sum(normals*polygon, axis=1)
        errors = np.asarray(context.get('edge_position_errors_m', [context['extra_position_error_m']]*len(polygon)))
        axes = np.vstack([np.c_[normals, np.zeros(len(normals))], [0, 0, 1], [0, 0, -1]])
        body = SIGNS*[.2, .2, .1]; padding = context['normal_padding_m']+context['extra_normal_position_error_m']
        minimum = np.inf; minimum_full = np.inf; contacts = 0; full_contacts = 0
        pieces = reconstruct_pieces(result['samples'], request['durations'])
        reserve = selected.get('additional_edge_reserve_m', 0.)
        if args.stage != 'attitude':
            tightened = dict(context, use_slab_clipped_support=True, edge_position_errors_m=(errors+reserve).tolist())
            if check_gate_envelope(pieces, request['durations'], **tightened)['status'] != 'enclosed':
                raise ValueError('claimed additional reserve does not reproduce')
            if row.get('verification_kind') == 'alternative' and reserve <= row['previous_reserve_tier_m']:
                raise ValueError('alternative reserve did not improve')
        for c, duration in zip(pieces, request['durations']):
            for index, u in enumerate(np.linspace(0, 1, 2001)):
                position = (poly.polyval(u, c)-context['gate_center']) @ context['gate_rotation']
                acceleration = poly.polyval(u, poly.polyder(c, 2, axis=0))/duration**2
                corners = body @ ideal_rotation(acceleration, context['yaw']).T @ context['gate_rotation']
                support = lower_support(corners, axes, np.deg2rad(5))
                if position[2]+support[-2] > padding or position[2]-support[-1] < -padding: continue
                minimum_full = min(minimum_full, float(min(normals @ position[:2]+support[:-2]-bounds-errors)))
                full_contacts += 1
                if index%10: continue
                for rotation in rotations:
                    vertices = clipped_vertices(corners @ rotation.T+position, padding)
                    if not len(vertices): continue
                    margin = float(np.min(vertices[:, :2] @ normals.T-bounds-errors))
                    if margin <= reserve: raise ValueError(f'sampled section reserve violation at {key}, margin {margin}')
                    minimum = min(minimum, margin); contacts += 1
        if not contacts or not full_contacts: raise ValueError('missing interaction samples')
        verified.append(dict(epoch=key[0], frame=key[1], kind=row.get('verification_kind', 'added'),
            additional_edge_reserve_m=reserve, dense_full_projection_minimum_m=minimum_full,
            sampled_section_minimum_m=minimum, section_pose_samples=contacts, dense_interaction_samples=full_contacts,
            interval_minimum_m=selected['envelope']['minimum_enclosed_margin_m'], metrics=selected['metrics']))
        print(f'verified {key}: section minimum {minimum:.6f} m', flush=True)
    report = dict(verified=len(verified), verified_added=len(added), verified_alternatives=len(alternatives),
        rows=verified, original_selections_identical=True,
        samples_per_piece=2001, section_time_stride=10, orientations_per_section=27,
        scope='Independent finite time/pose section clipping and exact backend reproduction; not a flight or formal uncertainty proof.')
    (run/f'gate_{args.stage}_verification.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__': main()
