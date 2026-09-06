import sys
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from alignment_gate_candidate_search import alignment_options
from retime_candidates import solve_requests, evaluate
from audit_candidate_dynamics import reconstruct_pieces

BINARY = sys.argv.pop(1)


class AlignmentGateSearchTest(unittest.TestCase):
    def test_options_keep_boundary_and_insert_only_a_forward_alignment_point(self):
        base = dict(start=[0, .2, 0], velocity=[.4, -.1, 0], waypoints=[[1, 0, 0], [1.5, 0, 0]], durations=[1., .5])
        options = alignment_options(base, [-1, 0, 0])
        self.assertGreater(len(options), 0)
        self.assertLessEqual(len(options), 36)
        crossing_times = [sum(o['request']['durations'][:2]) for o in options]
        self.assertEqual(crossing_times, sorted(crossing_times))
        for option in options:
            request = option['request']
            self.assertEqual(request['start'], base['start'])
            self.assertEqual(request['velocity'], base['velocity'])
            self.assertEqual(request['waypoints'][1:], base['waypoints'])
            self.assertGreater(request['waypoints'][0][0], 0)
            self.assertLess(request['waypoints'][0][0], 1)
            self.assertEqual(option['gate_knot_indices'], [2])
            self.assertLessEqual(sum(request['durations']), 10)

    def test_alignment_respects_rotated_gate_normal(self):
        base = dict(start=[.2, 0, 0], velocity=[-.1, .4, 0], waypoints=[[0, 1, 0], [0, 1.5, 0]], durations=[1., .5])
        options = alignment_options(base, [0, -1, 0])
        self.assertTrue(options)
        for option in options:
            pre = option['request']['waypoints'][0]
            self.assertEqual(pre[0], 0)
            self.assertGreater(pre[1], 0)
            self.assertLess(pre[1], 1)
        with self.assertRaises(ValueError): alignment_options(base, [0, -2, 0])

    def test_too_close_does_not_insert_a_waypoint_behind_the_aircraft(self):
        base = dict(start=[.8, 0, 0], velocity=[.4, 0, 0], waypoints=[[1, 0, 0], [1.5, 0, 0]], durations=[.25, .5])
        self.assertEqual(alignment_options(base, [-1, 0, 0]), [])

    def test_evaluation_uses_explicit_gate_knot_after_alignment(self):
        request = dict(start=[0, .2, 0], velocity=[.4, -.1, 0],
                       waypoints=[[.5, 0, 0], [1, 0, 0], [1.5, 0, 0]], durations=[1., 1., 1.])
        result = solve_requests(BINARY, [request])[0]
        matrix = np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]])
        q = Rotation.from_matrix(matrix).as_quat()
        center = np.array([1., 0, 0])
        points = center + np.array([[-.3, -.15, 0], [.3, -.15, 0], [.3, .15, 0], [-.3, .15, 0]]) @ matrix.T
        point = lambda p: dict(zip('xyz', p))
        message = dict(source_assessment=dict(assumed_pose_error_m=0.), planned_gates=[dict(
            plane_pose=dict(position=point(center), orientation=dict(zip('xyzw', q))),
            crossing_target=point(center), nominal_region=[point(p) for p in points], center_error_m=0., source_mask=1)])
        metrics = evaluate(message, result, request['durations'], gate_knot_indices=[2])
        self.assertEqual(metrics['contact_counts'], [1])
        self.assertTrue(metrics['nominal_contacts_inside'])
        pieces = reconstruct_pieces(result['samples'], request['durations'])
        acceleration = 2*pieces[2][2]
        expected_tilt = np.degrees(np.arctan2(np.linalg.norm(acceleration[:2]), acceleration[2]+9.81))
        self.assertAlmostEqual(metrics['crossing_ideal_tilt_deg'], expected_tilt, places=7)
        with self.assertRaises(ValueError): evaluate(message, result, request['durations'], gate_knot_indices=[1])
        with self.assertRaises(ValueError): evaluate(message, result, request['durations'], gate_knot_indices=[3])


if __name__ == '__main__': unittest.main()
