"""Compare actual-node region diagnostics with independent SciPy LP.

Usage: python3 -s verify_partial_region_budget_replay.py REPLAY_DIRECTORY
The directory contains assessment_replay.json and rolling_minco_shadow_replay.log;
its parent contains recorded_openvins_parameters.json. No live ROS or flight I/O.
"""
import json
import re
import sys
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation


def xyz(v):
    return np.array([v[k] for k in 'xyz'])


def fields(line):
    return dict(re.findall(r'(\w+)=([^\s]+)', line))


run = Path(sys.argv[1])
parameters = json.loads((run.parent / 'recorded_openvins_parameters.json').read_text())
translation = parameters['openvins.transform_translation_uncertainty_m']
angle = parameters['openvins.transform_rotation_uncertainty_rad']
assessments = {}
for record in json.loads((run / 'assessment_replay.json').read_text()):
    a = record['message']
    if a['status'] == 2:
        stamp = a['header']['stamp']
        key = (a['target_epoch'], a['source_frame_index'], stamp['sec'], stamp['nanosec'])
        assert key not in assessments
        assessments[key] = a

rows = []
cache = {}
prechecks = []
for line in (run / 'rolling_minco_shadow_replay.log').read_text().splitlines():
    if 'stage=partial_region_budget ' in line:
        f = fields(line)
        key = tuple(int(f[k]) for k in ('epoch', 'source_frame', 'source_sec', 'source_nsec'))
        a = assessments[key]
        points = np.array([xyz(v) for v in a['feasible_polygon']])
        q = a['plane_pose']['orientation']
        local = Rotation.from_quat([q[k] for k in 'xyzw']).inv().apply(
            points - xyz(a['plane_pose']['position']))[:, :2]
        edges = np.roll(local, -1, axis=0) - local
        normals = np.column_stack([-edges[:, 1], edges[:, 0]])
        normals /= np.linalg.norm(normals, axis=1)[:, None]
        if np.sum(local[:, 0] * np.roll(local[:, 1], -1) -
                  local[:, 1] * np.roll(local[:, 0], -1)) < 0:
            normals = -normals
        bounds = np.sum(normals * local, axis=1)
        lp = linprog([0., 0., -1.],
                     A_ub=np.column_stack([-normals, np.ones(len(normals))]),
                     b_ub=-bounds, bounds=[(None, None), (None, None), (0, None)],
                     method='highs')
        assert lp.success, key
        inradius = float(lp.x[2])
        budget = translation + float(np.max(np.linalg.norm(points, axis=1))) * angle
        assert abs(float(f['extra_transform_m']) - budget) < 1e-8, key
        # Exclude numerically marginal fixtures from a definite LP assertion.
        assert abs(inradius - budget) > 1e-7, key
        expected = 2 if inradius > budget else 1
        assert int(f['status']) == expected, (key, f, inradius, budget)
        if expected == 1:
            assert float(f['area_m2']) == 0., key
        assert f['full_region_checked'] == f['path_clearance_checked'] == '0'
        rows.append(dict(epoch=key[0], source_frame=key[1], status=expected,
                         extra_transform_m=budget, nominal_inradius_m=inradius,
                         current_partial=int(f['current_partial'])))
        cache[key[:2]] = expected
    elif 'stage=partial_full_region_precheck ' in line:
        f = fields(line)
        key = (int(f['epoch']), int(f['partial_frame']))
        assert cache[key] == int(f['partial_budget_status'])
        assert int(f['full_frame']) >= key[1]
        assert f['full_region_checked'] == f['identity_confirmed'] == f['path_clearance_checked'] == '0'
        prechecks.append(f)

assert rows and prechecks, 'actual-node budget/precheck logs missing'
report = dict(checked_partial_observations=len(rows),
              statuses=dict(Counter(str(r['status']) for r in rows)),
              transform_budget_range_m=[min(r['extra_transform_m'] for r in rows),
                                        max(r['extra_transform_m'] for r in rows)],
              nominal_inradius_range_m=[min(r['nominal_inradius_m'] for r in rows),
                                        max(r['nominal_inradius_m'] for r in rows)],
              association_prechecks=len(prechecks),
              historical_prechecks=sum(f['current_partial'] == '0' for f in prechecks),
              independent_lp_agrees=True, full_region_checked=False,
              path_clearance_checked=False,
              scope='Sufficient extra isotropic-transform diagnostic, not physical impossibility.')
(run / 'partial_region_budget_verified.json').write_text(json.dumps(report, indent=2))
(run / 'partial_region_budget_frames.json').write_text(json.dumps(rows, indent=2))
print(json.dumps(report, indent=2))
