import copy
import sys
import unittest
import numpy as np

from gate_attitude_candidate_search import gate_acceleration, desired_acceleration, corrected_request
from retime_candidates import solve_requests
from verify_gate_attitude_search import clipped_vertices, SIGNS

BINARY = sys.argv.pop(1)


class GateAttitudeSearchTest(unittest.TestCase):
    def test_independent_box_clipping_matches_linear_program(self):
        from scipy.optimize import linprog
        from scipy.spatial.transform import Rotation
        rng = np.random.default_rng(53)
        for _ in range(20):
            corners = SIGNS*[.2, .2, .1] @ Rotation.random(random_state=rng).as_matrix().T
            corners += rng.uniform(-.2, .2, 3)
            padding = rng.uniform(0, .2)
            section = clipped_vertices(corners, padding)
            for axis in ([1, 0, 0], [0, -1, 0]):
                solution = linprog(corners @ axis, A_ub=[corners[:, 2], -corners[:, 2]],
                    b_ub=[padding, padding], A_eq=np.ones((1, 8)), b_eq=[1], bounds=(0, None), method='highs')
                self.assertEqual(solution.success, bool(len(section)))
                if solution.success: self.assertAlmostEqual(solution.fun, float(min(section @ axis)), places=8)

    def test_desired_thrust_matches_upward_gate_axis(self):
        up = np.array([np.sin(.12), 0, np.cos(.12)])
        acceleration = desired_acceleration(up)
        thrust = acceleration + [0, 0, 9.81]
        np.testing.assert_allclose(thrust/np.linalg.norm(thrust), up)
        np.testing.assert_allclose(desired_acceleration(-up), acceleration)
        self.assertIsNone(desired_acceleration([1, 0, 0]))
        self.assertIsNone(desired_acceleration([np.sin(.4), 0, np.cos(.4)]))
        with self.assertRaises(ValueError): desired_acceleration([0, 0, 2])

    def test_actual_backend_correction_keeps_knots_and_matches_acceleration(self):
        request = dict(start=[0, .1, 0], velocity=[.4, -.1, 0],
                       waypoints=[[.5, 0, 0], [1, 0, 0], [1.5, 0, 0]], durations=[1., 1., 1.])
        probes = [request]
        for axis in range(3):
            probe = copy.deepcopy(request)
            probe['waypoints'][0][axis] += .01
            probes.append(probe)
        results = solve_requests(BINARY, probes)
        accelerations = [gate_acceleration(r, request['durations']) for r in results]
        jacobian = np.column_stack([(a-accelerations[0])/.01 for a in accelerations[1:]])
        np.testing.assert_allclose(jacobian, np.eye(3)*jacobian[0, 0], atol=1e-8)
        target = accelerations[0] + jacobian @ [.02, -.03, .04]
        adjusted, shift = corrected_request(request, [-1, 0, 0], accelerations[0], jacobian, target)
        np.testing.assert_allclose(shift, [.02, -.03, .04], atol=1e-9)
        self.assertEqual(adjusted['start'], request['start'])
        self.assertEqual(adjusted['velocity'], request['velocity'])
        self.assertEqual(adjusted['waypoints'][1:], request['waypoints'][1:])
        solved = solve_requests(BINARY, [adjusted])[0]
        np.testing.assert_allclose(gate_acceleration(solved, adjusted['durations']), target, atol=1e-7)
        np.testing.assert_allclose(solved['initial_acceleration'], [0, 0, 0], atol=1e-7)
        np.testing.assert_allclose(solved['terminal_velocity'], [0, 0, 0], atol=1e-7)

    def test_excess_shift_singular_response_and_wrong_side_are_rejected(self):
        request = dict(start=[0, 0, 0], velocity=[.4, 0, 0],
                       waypoints=[[.85, 0, 0], [1, 0, 0], [1.5, 0, 0]], durations=[1., 1., 1.])
        for jacobian, target in [(np.zeros((3, 3)), [0, 0, 0]),
                                 (np.eye(3), [0, .3, 0]), (np.eye(3), [.05, 0, 0])]:
            self.assertIsNone(corrected_request(request, [-1, 0, 0], np.zeros(3), jacobian, target))
        with self.assertRaises(ValueError):
            corrected_request(request, [-1, 0, 0], np.zeros(3), np.eye(3), [0, np.nan, 0])


if __name__ == '__main__': unittest.main()
