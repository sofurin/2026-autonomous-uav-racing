"""Compare original/re-timed candidates with conditional whole-body plane bounds.

Requires an explicit attitude-error scenario and planar/slab thickness assumption.
The user's approximate box/IMU center alignment is zero for this diagnostic.
"""
import argparse
import bisect
from collections import Counter
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from audit_candidate_dynamics import reconstruct_pieces, statistics
from audit_body_envelope_replay import xyz, rotation
from body_envelope import rectangle_budget
from swept_gate_envelope import check_gate_envelope, ideal_rotation, lower_support


def opening_without_body(message, gate):
    q = rotation(gate['plane_pose']['orientation'])
    center = xyz(gate['plane_pose']['position'])
    local = q.inv().apply(np.array([xyz(v) for v in gate['nominal_region']])-center)
    if np.max(abs(local[:, 2])) > 1e-7: raise ValueError('nonplanar source opening')
    a = message['source_assessment']
    old_size = np.array([a['assumed_plane_body_width_m'], a['assumed_plane_body_height_m']])
    if gate['shape'] == 1 and gate['source_mask'] in (1, 2):
        rectangle_budget(local[:, :2], old_size, -old_size/2, old_size/2, 0, [0, 0])
        low = local[:, :2].min(axis=0)-old_size/2
        high = local[:, :2].max(axis=0)+old_size/2
        return np.array([[low[0], low[1]], [high[0], low[1]], [high[0], high[1]], [low[0], high[1]]])
    if gate['shape'] == 2 and gate['source_mask'] == 1:
        radii = np.linalg.norm(local[:, :2], axis=1)
        if len(radii) != 32 or radii.min() <= 0 or np.ptp(radii) > 1e-7:
            raise ValueError('reviewed 32-gon circle approximation required')
        # Recover the conservative inscribed 32-gon at (opening radius -
        # tracking - safety), then support the actual 3-D box on its edges.
        return local[:, :2] * ((radii.mean()+np.linalg.norm(old_size)/2)/radii.mean())
    raise ValueError('merged opening cannot be recovered by inverse erosion')


def crossing_margin(coefficients, duration, gate_q, opening, yaw, extra, angular_error):
    from numpy.polynomial import polynomial as poly
    import itertools
    acceleration = poly.polyval(1., poly.polyder(coefficients, 2, axis=0))/duration**2
    body = np.array(list(itertools.product([-1, 1], repeat=3))) * [.2, .2, .1]
    corners = body @ ideal_rotation(acceleration, yaw).T @ gate_q.as_matrix()
    edges = np.roll(opening, -1, axis=0)-opening
    normals = np.column_stack([-edges[:, 1], edges[:, 0]])/np.linalg.norm(edges, axis=1)[:, None]
    if np.sum(opening[:, 0]*np.roll(opening[:, 1], -1)-opening[:, 1]*np.roll(opening[:, 0], -1)) < 0:
        normals = -normals
    return normals, lower_support(corners, np.column_stack([normals, np.zeros(len(normals))]), angular_error) - np.sum(normals*opening, axis=1)-extra


class RecordedGateEnvelopes:
    """One event-time geometry/error source shared by audit and joint search."""
    def __init__(self, root):
        from passage_subset import Subset, header_ns
        data = Subset(Path(root)/'subset.tar')
        self.odom = [m for _, m in data.records('/ov_msckf/odomimu')]
        data.tar.close()
        self.times = [header_ns(m) for m in self.odom]
        if not self.times or any(b <= a for a, b in zip(self.times, self.times[1:])):
            raise ValueError('ordered VIO required')
        self.params = json.loads((Path(root)/'recorded_openvins_parameters.json').read_text())
        self.time_offset = round(self.params['openvins.camera_to_imu_offset_s']*1e9)
        prefix = 'openvins.imu_from_camera_depth_optical.'
        self.ep = np.array([self.params[prefix+'translation.'+k] for k in 'xyz'])
        self.er = rotation({k: self.params[prefix+'rotation.'+k] for k in 'xyzw'})

    def context_for(self, message, angular_error_rad, half_thickness_m, *, directional_normal_error=False):
        if message['crossing_authorized'] or message['path_clearance_checked'] or len(message['planned_gates']) != 1:
            raise ValueError('one-gate uncertified replay required')
        gate = message['planned_gates'][0]
        a = message['source_assessment']; stamp = message['header']['stamp']
        query = stamp['sec']*10**9+stamp['nanosec']+self.time_offset
        i = bisect.bisect_left(self.times, query)
        if not 0 < i < len(self.times) or self.times[i]-self.times[i-1] > round(self.params['openvins.maximum_bracket_gap_s']*1e9):
            raise ValueError('missing event-time VIO bracket')
        fraction = (query-self.times[i-1])/(self.times[i]-self.times[i-1])
        poses = [self.odom[j].pose.pose for j in (i-1, i)]
        r = Slerp([0, 1], Rotation.concatenate([rotation({k: getattr(p.orientation, k) for k in 'xyzw'}) for p in poses]))(fraction)
        head = sum(w*np.array([getattr(p.position, k) for k in 'xyz']) for w, p in zip((1-fraction, fraction), poses))
        if np.linalg.norm(head-xyz(message['start_position'])) > 1e-7: raise ValueError('source head mismatch')
        rm = r.as_matrix(); yaw = float(np.arctan2(rm[1, 0], rm[0, 0]))
        opening = opening_without_body(message, gate)
        q = rotation(gate['plane_pose']['orientation']); center = xyz(gate['plane_pose']['position'])
        extra = gate['center_error_m']; local_pose = 0.
        if gate['source_mask'] == 2:
            local_pose = a['assumed_pose_error_m']; extra -= local_pose
            world = center + q.apply(np.column_stack([opening, np.zeros(len(opening))]))
            camera = (r*self.er).inv().apply(world-(head+r.apply(self.ep)))
            extra = max(extra, self.params['openvins.transform_translation_uncertainty_m'] +
                        self.params['openvins.transform_rotation_uncertainty_rad']*np.linalg.norm(camera, axis=1).max())
        context = dict(gate_rotation=q.as_matrix(), gate_center=center, opening_polygon=opening,
                    extra_position_error_m=float(extra), center_offset_body_m=[0, 0, 0],
                    attitude_error_rad=angular_error_rad,
                    normal_padding_m=float(a['assumed_tracking_error_m']+a['assumed_safety_margin_m']+local_pose+half_thickness_m),
                    yaw=yaw)
        if directional_normal_error and gate['source_mask'] == 1:
            from directional_rotation_error import rotation_projection_displacement
            camera_to_center = center-(head+r.apply(self.ep))
            theta = self.params['openvins.transform_rotation_uncertainty_rad']
            isotropic_rotation = np.linalg.norm(camera_to_center)*theta
            remaining = extra-isotropic_rotation
            if remaining < self.params['openvins.transform_translation_uncertainty_m']-1e-8:
                raise ValueError('full-source error decomposition inconsistent')
            directional_rotation = rotation_projection_displacement(camera_to_center, q.as_matrix()[:, 2], theta)
            guard = 1e-9*max(1., abs(extra), float(np.linalg.norm(camera_to_center)))
            context['extra_normal_position_error_m'] = float(min(extra, remaining+directional_rotation+guard))
        return context


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset_root', type=Path)
    parser.add_argument('run')
    parser.add_argument('--attitude-error-deg', type=float, required=True)
    parser.add_argument('--gate-half-thickness-m', type=float, required=True)
    args = parser.parse_args()
    if not 0 <= args.attitude_error_deg <= 30 or not 0 <= args.gate_half_thickness_m <= .5:
        raise ValueError('finite bounded explicit scenario required')
    angular = np.deg2rad(args.attitude_error_deg)
    run = args.dataset_root/args.run
    retimed = {(r['epoch'], r['frame']): r for r in json.loads((run/'retiming_audit_frames.json').read_text())}
    messages = [r['message'] for r in json.loads((run/'unified_plan_replay.json').read_text()) if r['message']['status'] == 1]
    if len(retimed) != len(messages): raise ValueError('retiming/source coverage mismatch')
    contexts = RecordedGateEnvelopes(args.dataset_root)
    rows, skipped = [], Counter()
    for index, m in enumerate(messages):
        if m['crossing_authorized'] or m['path_clearance_checked'] or len(m['planned_gates']) != 1:
            raise ValueError('one-gate uncertified replay required')
        gate = m['planned_gates'][0]
        if gate['source_mask'] == 3:
            skipped['merged_opening'] += 1; continue
        selected = retimed[(m['target_epoch'], m['source_frame_index'])]['selected']
        if selected is None:
            skipped['no_retimed_candidate'] += 1; continue
        context = contexts.context_for(m, angular, args.gate_half_thickness_m)
        q = Rotation.from_matrix(context['gate_rotation']); center = context['gate_center']
        opening = context['opening_polygon']; yaw = context['yaw']; extra = context['extra_position_error_m']
        variants = {}
        original_start_velocity = None
        for name, samples, durations in [('original', [xyz(p) for p in m['trajectory_samples']], m['piece_durations_s']),
                                         ('retimed', selected['samples'], selected['metrics']['durations_s'])]:
            pieces = reconstruct_pieces(samples, durations)
            velocity = pieces[0][1]/durations[0]
            if original_start_velocity is None: original_start_velocity = velocity
            elif np.linalg.norm(velocity-original_start_velocity) > 1e-6: raise ValueError('initial velocity changed')
            expected = np.array([xyz(m['start_position']), xyz(gate['crossing_target']), xyz(m['terminal_position'])])
            if np.max(np.linalg.norm(np.array(samples)[[0, 32, 64]]-expected, axis=1)) > 1e-7:
                raise ValueError('re-timed source waypoints mismatch')
            result = check_gate_envelope(pieces, durations, **context)
            normals, supports = crossing_margin(pieces[0], durations[0], q, opening, yaw, float(extra), angular)
            target = q.inv().apply(xyz(gate['crossing_target'])-center)[:2]
            result['center_crossing_margin_m'] = float(np.min(normals @ target + supports))
            if 'witness_time_s' in result:
                result['witness_after_center_crossing_s'] = result['witness_time_s']-durations[0]
            variants[name] = result
        rows.append(dict(epoch=m['target_epoch'], frame=m['source_frame_index'], shape=gate['shape'],
                         mask=gate['source_mask'], extra_position_error_m=float(extra), variants=variants))
        if index % 100 == 0: print(f'checked {index+1}/{len(messages)}', flush=True)

    def summary(items):
        return dict(count=len(items), **{name: dict(
            statuses=dict(Counter(row['variants'][name]['status'] for row in items)),
            center_only_positive=sum(row['variants'][name]['center_crossing_margin_m'] > 1e-8 for row in items),
            center_positive_but_whole_body_failed=sum(row['variants'][name]['center_crossing_margin_m'] > 1e-8 and
                row['variants'][name]['status'] != 'enclosed' for row in items),
            interval_work=statistics([row['variants'][name]['intervals_checked'] for row in items])) for name in ('original', 'retimed')})
    report = dict(source_candidates=len(messages), analyzed=len(rows), skipped=dict(skipped),
                  assumptions=dict(body_dimensions_m=[.4, .4, .2], center_from_imu_m=[0, 0, 0],
                                   attitude_error_deg=args.attitude_error_deg, gate_half_thickness_m=args.gate_half_thickness_m,
                                   attitude_model='ideal no-drag, original constant VIO heading; perfect reference tracking only when error=0'),
                  combined=summary(rows), by_source={f'{shape}_{mask}': summary([r for r in rows if (r['shape'], r['mask']) == (shape, mask)])
                      for shape, mask in sorted({(r['shape'], r['mask']) for r in rows})},
                  improved_to_enclosed=sum(r['variants']['original']['status'] != 'enclosed' and r['variants']['retimed']['status'] == 'enclosed' for r in rows),
                  lost_enclosure=sum(r['variants']['original']['status'] == 'enclosed' and r['variants']['retimed']['status'] != 'enclosed' for r in rows),
                  path_clearance_checked=False, crossing_authorized=False,
                  unresolved=['actual opening dimensions and thickness', 'gate direction uncertainty', 'actual attitude and tracking errors',
                              'residual IMU/body alignment', 'unseen obstacles and free space', 'formal directed-rounding enclosure'],
                  scope='Conditional whole-body sufficient envelope at known gate planes, using numerical analytic time-interval bounds; not collision or flight certification.')
    tag = f"swept_gate_{args.attitude_error_deg:g}deg_{args.gate_half_thickness_m:g}m"
    (run/(tag+'.json')).write_text(json.dumps(report, indent=2))
    (run/(tag+'_frames.json')).write_text(json.dumps(rows, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__': main()
