"""Retrospective recorded VIO crossings versus assumed full-rectangle openings.

Multiple source planes describe the same physical event. Old observations are
used retrospectively, never revived as online evidence. Sampled overlap checks
and interpolated center crossings are not continuous collision certification.
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from body_envelope import projected_intervals
from audit_candidate_dynamics import statistics


def forward_plane_crossings(times, distances, maximum_gap):
    times = np.asarray(times, dtype=float)
    distances = np.asarray(distances, dtype=float)
    if (times.ndim != 1 or len(times) < 2 or distances.shape != times.shape or
            not np.all(np.isfinite(times)) or not np.all(np.isfinite(distances)) or
            np.any(np.diff(times) <= 0) or not np.isfinite(maximum_gap) or maximum_gap <= 0):
        raise ValueError('ordered finite samples and positive gap required')
    events = []; tolerance = 1e-10
    for i in range(len(times)-1):
        if times[i+1]-times[i] > maximum_gap: continue
        if distances[i] > tolerance and distances[i+1] < -tolerance:
            events.append((i, i+1, float(distances[i]/(distances[i]-distances[i+1]))))
        elif (i > 0 and times[i]-times[i-1] <= maximum_gap and abs(distances[i]) <= tolerance and
              distances[i-1] > tolerance and distances[i+1] < -tolerance):
            events.append((i, i+1, 0.))
    return events


def rectangle_snapshot(position, body_rotation, gate_rotation, gate_center, opening_size,
                       body_size, edge_budget, angular_error):
    matrix = np.asarray(gate_rotation, dtype=float)
    local = (np.asarray(position)-gate_center) @ matrix
    half = np.asarray(opening_size, dtype=float)/2
    if half.shape != (2,) or not np.all(np.isfinite(half)) or np.any(half <= 0) or not np.isfinite(edge_budget) or edge_budget < 0:
        raise ValueError('positive rectangular opening and nonnegative budget required')
    low, high = projected_intervals(body_size, matrix.T @ body_rotation, [0, 0, 0], angular_error)
    margin = float(np.min(np.r_[local[:2]+low[:2]+half, half-local[:2]-high[:2]])-edge_budget)
    return dict(margin_m=margin, projected_height_m=float(high[1]-low[1]),
                local_center_m=local.tolist(), normal_extent_m=[float(local[2]+low[2]), float(local[2]+high[2])])


def main():
    from passage_subset import Subset, header_ns
    from audit_swept_gate_replay import RecordedGateEnvelopes
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset_root', type=Path)
    parser.add_argument('run')
    args = parser.parse_args(); run = args.dataset_root/args.run
    data = Subset(args.dataset_root/'subset.tar')
    records = list(data.records('/ov_msckf/odomimu')); origin = data.t0; data.tar.close()
    bag = np.array([t for t, _ in records], dtype=np.int64)
    stamps = np.array([header_ns(m) for _, m in records], dtype=np.int64)
    if len(records) < 2 or np.any(np.diff(stamps) <= 0) or np.any(np.diff(bag) <= 0):
        raise ValueError('ordered VIO source and storage timestamps required')
    positions = np.array([[getattr(m.pose.pose.position, k) for k in 'xyz'] for _, m in records])
    quaternions = np.array([[getattr(m.pose.pose.orientation, k) for k in 'xyzw'] for _, m in records])
    if not np.all(np.isfinite(positions)) or not np.all(np.isfinite(quaternions)) or np.max(abs(np.linalg.norm(quaternions, axis=1)-1)) > 1e-6:
        raise ValueError('finite positions and unit VIO quaternions required')
    rotations = Rotation.from_quat(quaternions).as_matrix()
    transitions = json.loads((args.dataset_root/'mission_transitions.json').read_text())
    windows = {}
    for i, state in enumerate(transitions['state'][:-1]):
        if state['value'] != 'gate_cross': continue
        epoch = [e['value'] for e in transitions['target_epoch'] if e['bag_ns'] <= state['bag_ns']][-1]
        if epoch in windows: raise ValueError('multiple crossing command windows for one epoch')
        windows[epoch] = (state['bag_ns'], transitions['state'][i+1]['bag_ns'])
    contexts = RecordedGateEnvelopes(args.dataset_root)
    messages = [r['message'] for r in json.loads((run/'unified_plan_replay.json').read_text()) if r['message']['status'] == 1]
    if not 1 <= len(messages) <= 2000: raise ValueError('bounded candidate sources required')
    variants = dict(measured_geometry=([.33, .33, .15], 0., False),
                    measured_with_position_budget=([.33, .33, .15], 0., True),
                    measured_with_all_budgets=([.33, .33, .15], np.deg2rad(5), True),
                    expanded_with_all_budgets=([.4, .4, .2], np.deg2rad(5), True))
    rows = []; skipped = Counter()
    for message in messages:
        if len(message['planned_gates']) != 1: raise ValueError('one-gate source required')
        gate = message['planned_gates'][0]; epoch = message['target_epoch']
        if (gate['shape'], gate['source_mask']) != (1, 1):
            skipped['not_full_single_source_rectangle'] += 1; continue
        if epoch not in windows:
            skipped['no_recorded_crossing_command_window'] += 1; continue
        context = contexts.context_for(message, 0., 0.)
        a = message['source_assessment']; opening = [a['assumed_opening_width_m'], a['assumed_opening_height_m']]
        edge_budget = a['assumed_tracking_error_m']+a['assumed_safety_margin_m']+context['extra_position_error_m']
        ids = np.flatnonzero((bag >= windows[epoch][0]) & (bag <= windows[epoch][1]))
        # The control state may end before the error-expanded rear body has
        # cleared this plane. Retain one second on each side for overlap only;
        # crossing identity is still established inside the command window.
        overlap_ids = np.flatnonzero((bag >= windows[epoch][0]-10**9) & (bag <= windows[epoch][1]+10**9))
        if len(ids) < 2: raise ValueError('crossing window lacks VIO')
        times = (stamps[ids]-stamps[ids[0]])*1e-9
        signed = (positions[ids]-context['gate_center']) @ context['gate_rotation'][:, 2]
        events = forward_plane_crossings(times, signed, .1)
        row = dict(epoch=epoch, frame=message['source_frame_index'], crossing_count=len(events),
                   opening_assumption_m=opening, total_edge_budget_m=float(edge_budget),
                   maximum_sample_gap_s=float(np.max(np.diff(stamps[overlap_ids]))*1e-9), variants={})
        if len(events) != 1:
            rows.append(row); continue
        lo, hi, fraction = events[0]; j, k = ids[lo], ids[hi]
        source = message['header']['stamp']['sec']*10**9+message['header']['stamp']['nanosec']+contexts.time_offset
        age = float((stamps[j]-source)*1e-9+fraction*(stamps[k]-stamps[j])*1e-9)
        if age < 0: raise ValueError('source plane was observed after retrospective crossing')
        position = (1-fraction)*positions[j]+fraction*positions[k]
        rotation = Slerp([0., 1.], Rotation.from_quat(quaternions[[j, k]]))(fraction).as_matrix()
        row.update(source_age_at_crossing_s=age,
                   crossing_storage_time_relative_s=float((bag[j]-origin)*1e-9+fraction*(bag[k]-bag[j])*1e-9))
        for name, (body, angle, include_budget) in variants.items():
            budget = edge_budget if include_budget else 0.
            snapshot = rectangle_snapshot(position, rotation, context['gate_rotation'], context['gate_center'], opening, body, budget, angle)
            # Include the interpolated crossing plus recorded body/plane-overlap
            # samples. This does not bound motion between those samples.
            margins = [snapshot['margin_m']]; interaction_ids = []
            for at in overlap_ids:
                value = rectangle_snapshot(positions[at], rotations[at], context['gate_rotation'], context['gate_center'], opening, body, budget, angle)
                if value['normal_extent_m'][0] <= budget and value['normal_extent_m'][1] >= -budget:
                    margins.append(value['margin_m']); interaction_ids.append(int(at))
            snapshot.update(minimum_sampled_overlap_margin_m=min(margins), overlap_recorded_samples=len(interaction_ids),
                            overlap_window_truncated=bool(interaction_ids and (interaction_ids[0] == overlap_ids[0] or interaction_ids[-1] == overlap_ids[-1])))
            row['variants'][name] = snapshot
        rows.append(row)
    matched = [r for r in rows if r['crossing_count'] == 1]

    def summarize(items):
        return dict(source_planes=len(items), source_age_s=statistics([r['source_age_at_crossing_s'] for r in items]),
            crossing_time_s=statistics([r['crossing_storage_time_relative_s'] for r in items]),
            variants={name: dict(center_margin_m=statistics([r['variants'][name]['margin_m'] for r in items]),
                sampled_overlap_margin_m=statistics([r['variants'][name]['minimum_sampled_overlap_margin_m'] for r in items]),
                center_positive=sum(r['variants'][name]['margin_m'] > 0 for r in items),
                sampled_positive=sum(r['variants'][name]['minimum_sampled_overlap_margin_m'] > 0 for r in items),
                truncated_windows=sum(r['variants'][name]['overlap_window_truncated'] for r in items)) for name in variants})

    report = dict(source_candidates=len(messages), analyzed_source_planes=len(rows), matched_source_planes=len(matched), skipped=dict(skipped),
                  physical_crossing_command_epochs=sorted({r['epoch'] for r in matched}),
                  by_epoch={str(epoch): summarize([r for r in matched if r['epoch'] == epoch]) for epoch in sorted({r['epoch'] for r in matched})},
                  latest_source_per_epoch={str(epoch): min([r for r in matched if r['epoch'] == epoch], key=lambda r:r['source_age_at_crossing_s'])
                      for epoch in sorted({r['epoch'] for r in matched})},
                  maximum_sample_gap_s=max((r['maximum_sample_gap_s'] for r in rows), default=None),
                  overlap_window_padding_s=1.,
                  path_clearance_checked=False, crossing_authorized=False,
                  scope='Retrospective VIO geometry at assumed static full-rectangle planes. Multiple source planes per physical crossing; no actual opening-size or continuous collision certificate.')
    (run/'recorded_crossing_audit.json').write_text(json.dumps(report, indent=2))
    (run/'recorded_crossing_audit_frames.json').write_text(json.dumps(rows, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__': main()
