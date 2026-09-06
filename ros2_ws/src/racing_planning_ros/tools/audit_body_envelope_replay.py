"""Recorded-image body projection sensitivity, not future trajectory clearance.

Requires the reviewed 2026-09-05 unified replay and its independent verification.
Only unmerged rectangular regions have an invertible aligned-box erosion here.
Circles and merged regions are counted as unsupported, never silently accepted.
"""
import argparse
import bisect
from collections import Counter
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from body_envelope import projected_intervals, rectangle_budget
from audit_candidate_dynamics import statistics


def xyz(value):
    return np.array([value[k] for k in 'xyz'], dtype=float)


def rotation(value):
    q = np.array([value[k] for k in 'xyzw'], dtype=float)
    if not np.all(np.isfinite(q)) or abs(np.linalg.norm(q) - 1) > 1e-6:
        raise ValueError('non-unit recorded quaternion')
    return Rotation.from_quat(q)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset_root', type=Path)
    parser.add_argument('run')
    parser.add_argument('--center-offset-body-m', nargs=3, type=float, required=True,
                        help='Explicit diagnostic assumption relative to VIO IMU, not calibration')
    args = parser.parse_args()
    root, run = args.dataset_root, args.dataset_root / args.run
    verified = json.loads((run / 'unified_pipeline_verified.json').read_text())
    if not verified['deduplicated_source_candidates'] or not verified['one_target_id_per_epoch']:
        raise ValueError('independently verified replay required')
    full_batches = {row['message']['source_frame_index']: row['message']
                    for row in json.loads((run / 'unified_batch_replay.json').read_text())}
    from passage_subset import Subset, header_ns
    data = Subset(root / 'subset.tar')
    odom = [m for _, m in data.records('/ov_msckf/odomimu')]
    times = [header_ns(m) for m in odom]
    if not times or any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError('strictly increasing odometry required')
    params = json.loads((root / 'recorded_openvins_parameters.json').read_text())
    offset_ns = round(params['openvins.camera_to_imu_offset_s'] * 1e9)
    prefix = 'openvins.imu_from_camera_depth_optical.'
    ep = np.array([params[prefix + 'translation.' + k] for k in 'xyz'])
    er = rotation({k: params[prefix + 'rotation.' + k] for k in 'xyzw'})
    translation_error = float(params['openvins.transform_translation_uncertainty_m'])
    rotation_error = float(params['openvins.transform_rotation_uncertainty_rad'])
    maximum_gap_ns = round(params['openvins.maximum_bracket_gap_s'] * 1e9)
    if (not np.isfinite(translation_error) or translation_error <= 0 or
            not np.isfinite(rotation_error) or rotation_error <= 0 or maximum_gap_ns <= 0):
        raise ValueError('positive recorded transform bounds required')

    def event_state(stamp):
        query = stamp + offset_ns
        i = bisect.bisect_left(times, query)
        if not 0 < i < len(times) or times[i] - times[i - 1] > maximum_gap_ns:
            raise ValueError('missing recorded event-time VIO bracket')
        alpha = (query - times[i - 1]) / (times[i] - times[i - 1])
        poses = [odom[k].pose.pose for k in (i - 1, i)]
        rotations = [rotation({k: getattr(p.orientation, k) for k in 'xyzw'}) for p in poses]
        attitude = Slerp([0, 1], Rotation.concatenate(rotations))(alpha)
        position = sum(w * np.array([getattr(p.position, k) for k in 'xyz'])
                       for w, p in zip((1 - alpha, alpha), poses))
        return attitude, position

    rows, skipped = [], Counter()
    scenario_angles = {'snapshot': 0, 'rotation_ball_5deg': 5, 'rotation_ball_10deg': 10,
                       'rotation_ball_15deg': 15, 'rotation_ball_20deg': 20}
    candidates = 0
    for entry in json.loads((run / 'unified_plan_replay.json').read_text()):
        message = entry['message']
        if message['status'] != 1:
            continue
        candidates += 1
        if message['crossing_authorized'] or message['path_clearance_checked']:
            raise ValueError('only uncertified shadow candidates are supported')
        if len(message['planned_gates']) != 1:
            raise ValueError('this recorded acceptance dataset must have one-gate candidates')
        gate = message['planned_gates'][0]
        if gate['shape'] != 1 or gate['source_mask'] not in (1, 2):
            skipped[f"shape_{gate['shape']}_mask_{gate['source_mask']}"] += 1
            continue
        stamp = message['header']['stamp']
        attitude, head = event_state(stamp['sec'] * 10**9 + stamp['nanosec'])
        if np.linalg.norm(head - xyz(message['start_position'])) > 1e-7:
            raise ValueError('event-time head differs from published start')
        q = rotation(gate['plane_pose']['orientation'])
        center = xyz(gate['plane_pose']['position'])
        points = q.inv().apply(np.array([xyz(p) for p in gate['nominal_region']]) - center)
        if np.max(abs(points[:, 2])) > 1e-7:
            raise ValueError('nonplanar nominal region')
        target = q.inv().apply(xyz(gate['crossing_target']) - center)[:2]
        assessment = message['source_assessment']
        old_size = np.array([assessment['assumed_plane_body_width_m'],
                             assessment['assumed_plane_body_height_m']])
        extra = gate['center_error_m']
        if gate['source_mask'] == 2:
            extra -= assessment['assumed_pose_error_m']
            if assessment['status'] != 2:
                raise ValueError('partial region requires current conditional assessment')
        baseline = rectangle_budget(points[:, :2], old_size, -old_size / 2,
                                    old_size / 2, extra, target)
        if not gate['error_region_checked'] or baseline['nonempty'] != gate['error_region_nonempty']:
            raise ValueError('baseline position budget failed to reproduce')
        ledger = dict(tracking_per_side_m=assessment['assumed_tracking_error_m'],
                      safety_per_side_m=assessment['assumed_safety_margin_m'],
                      local_pose_already_applied_m=assessment['assumed_pose_error_m'] if gate['source_mask'] == 2 else 0.,
                      total_extra_position_per_side_m=float(extra))
        ledger['hypothesis_height_loss_m'] = float(assessment['assumed_opening_height_m'] - old_size[1] -
            2 * (ledger['tracking_per_side_m'] + ledger['safety_per_side_m'] + ledger['local_pose_already_applied_m']) -
            np.ptp(points[:, 1]))
        if gate['source_mask'] == 1:
            batch = full_batches[message['source_frame_index']]
            if batch['header']['stamp'] != stamp:
                raise ValueError('full batch source stamp mismatch')
            camera_position = head + attitude.apply(ep)
            matches = [d for d in batch['detections'] if d['shape'] == 1 and not d['is_partial'] and
                       np.linalg.norm(camera_position + (attitude * er).apply(xyz(d['pose']['position'])) - center) < 1e-7]
            if len(matches) != 1:
                raise ValueError('unique source rectangle required for error ledger')
            detection = matches[0]
            rms = float(detection['plane_rms_m'])
            range_error = float(np.linalg.norm(xyz(detection['pose']['position']))) * rotation_error
            base_plus_roundoff = float(extra - rms - translation_error - range_error)
            # This acceptance profile has an explicit 0.08 m rectangle base.
            # Check rather than silently assuming the current data still use it.
            if abs(base_plus_roundoff - .08) > 1e-7:
                raise ValueError('recorded rectangle base does not match reviewed 0.08 m profile')
            ledger.update(detector_base_and_roundoff_m=base_plus_roundoff,
                          plane_rms_m=rms, transform_translation_m=translation_error,
                          transform_range_rotation_m=range_error)
        scenarios = {}
        for name, degrees in scenario_angles.items():
            low, high = projected_intervals([.4, .4, .2], (q.inv() * attitude).as_matrix(),
                                           args.center_offset_body_m, np.deg2rad(degrees))
            new_extra = extra
            if gate['source_mask'] == 2:
                # Expanding the region can increase its range-dependent transform
                # error. Recompute that range; never reduce the recorded budget.
                nominal = rectangle_budget(points[:, :2], old_size, low[:2], high[:2], 0, target)
                if nominal['nonempty']:
                    widths = np.array(nominal['widths_m'])
                    local = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * widths / 2 + nominal['center_m']
                    world = center + q.apply(np.column_stack([local, np.zeros(4)]))
                    camera_position = head + attitude.apply(ep)
                    camera = (attitude * er).inv().apply(world - camera_position)
                    new_extra = max(extra, translation_error + rotation_error *
                                    float(np.max(np.linalg.norm(camera, axis=1))))
            result = rectangle_budget(points[:, :2], old_size, low[:2], high[:2], new_extra, target)
            result.update(projected_width_m=float(high[0] - low[0]),
                          projected_height_m=float(high[1] - low[1]),
                          extra_position_error_m=float(new_extra))
            scenarios[name] = result
        rows.append(dict(epoch=message['target_epoch'], frame=message['source_frame_index'],
                         source_mask=gate['source_mask'], baseline=baseline, error_ledger=ledger, scenarios=scenarios))
    if candidates != verified['candidates'] or candidates != len(rows) + sum(skipped.values()):
        raise ValueError('incomplete candidate accounting')

    def summary(selected):
        return dict(count=len(selected), baseline_nonempty=sum(r['baseline']['nonempty'] for r in selected),
                    error_ledger={key: statistics([r['error_ledger'][key] for r in selected if key in r['error_ledger']])
                                  for key in sorted({k for r in selected for k in r['error_ledger']})},
                    scenarios={name: dict(
                        nonempty=sum(r['scenarios'][name]['nonempty'] for r in selected),
                        existing_target_inside=sum(r['scenarios'][name]['target_margin_m'] > 1e-9 for r in selected),
                        projected_height_range_m=[float(f([r['scenarios'][name]['projected_height_m'] for r in selected]))
                                                  for f in (min, max)],
                        minimum_remaining_width_range_m=[float(f([r['scenarios'][name]['minimum_width_m'] for r in selected]))
                                                         for f in (min, max)])
                               for name in scenario_angles} if selected else {})

    report = dict(total_candidates=candidates, analyzed_rectangles=len(rows), skipped=dict(skipped),
                  body_dimensions_m=[.4, .4, .2], user_measured_including_propellers_m=[.33, .33, .15],
                  assumed_box_center_from_imu_body_m=args.center_offset_body_m,
                  assumed_body_axes='VIO IMU FLU axes from PX4 bridge; box alignment is a diagnostic assumption',
                  user_center_statement='Flight-controller IMU approximately coincides with body center; residual not measured',
                  angle_scenarios_degrees=scenario_angles, combined=summary(rows),
                  by_source={str(mask): summary([r for r in rows if r['source_mask'] == mask]) for mask in (1, 2)},
                  path_clearance_checked=False, crossing_authorized=False,
                  unresolved=['residual box center/axis alignment error relative to IMU', 'future attitude and tracking bounds',
                              'actual opening sizes', 'gate angular uncertainty', 'swept path and unseen obstacles'],
                  scope='Conditional image-time rectangular plane budgets only. Rotation balls are sensitivity scenarios, not flight limits.')
    (run / 'body_envelope_audit.json').write_text(json.dumps(report, indent=2))
    (run / 'body_envelope_audit_frames.json').write_text(json.dumps(rows, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
