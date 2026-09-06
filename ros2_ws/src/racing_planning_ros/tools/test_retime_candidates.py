"""Run against the same C++ backend used by the unified shadow node."""
import sys
import unittest
import numpy as np
from retime_candidates import solve_requests, request_from_message, meets_policy

BINARY = sys.argv.pop(1)


class RetimeCandidatesTest(unittest.TestCase):
    def test_resolve_preserves_initial_velocity_and_all_waypoints(self):
        requests = [dict(start=[0, 0, 0], velocity=[.4, .1, 0],
                         waypoints=[[1, .2, 0], [1.5, .2, 0]], durations=[1., t])
                    for t in (.5, 1.)]
        results = solve_requests(BINARY, requests)
        for request, result in zip(requests, results):
            self.assertIsNotNone(result)
            np.testing.assert_allclose(result['initial_velocity'], request['velocity'], atol=1e-8)
            np.testing.assert_allclose(result['initial_acceleration'], [0, 0, 0], atol=1e-8)
            np.testing.assert_allclose(result['terminal_velocity'], [0, 0, 0], atol=1e-8)
            np.testing.assert_allclose(result['terminal_acceleration'], [0, 0, 0], atol=1e-8)
            np.testing.assert_allclose(np.array(result['samples'])[[32, 64]], request['waypoints'], atol=1e-8)
        self.assertGreater(np.max(abs(np.array(results[0]['samples']) - results[1]['samples'])), .01)

    def test_request_reconstruction_keeps_nonzero_initial_velocity(self):
        # Position = v*t gives an exactly recoverable derivative in physical time.
        m = dict(piece_durations_s=[2., .5], start_position=dict(x=0., y=0., z=0.),
                 terminal_position=dict(x=1., y=0., z=0.),
                 planned_gates=[dict(crossing_target=dict(x=.8, y=0., z=0.))],
                 trajectory_samples=[dict(x=.4*t, y=0., z=0.) for t in
                                     np.r_[np.linspace(0, 2, 33), np.linspace(2, 2.5, 33)[1:]]])
        request = request_from_message(m)
        np.testing.assert_allclose(request['velocity'], [.4, 0, 0], atol=1e-10)

    def test_invalid_duration_never_enters_backend(self):
        with self.assertRaises(ValueError):
            solve_requests(BINARY, [dict(start=[0, 0, 0], velocity=[0, 0, 0],
                                        waypoints=[[1, 0, 0]], durations=[0])])

    def test_dynamics_cannot_override_missing_or_repeated_plane_contacts(self):
        metrics = dict(nominal_contacts_inside=True, contact_counts=[1],
                       maximum_acceleration_m_s2=2., maximum_ideal_tilt_deg=10.)
        self.assertTrue(meets_policy(metrics, 3, 15))
        for key, value in [('nominal_contacts_inside', False), ('contact_counts', [2]),
                           ('maximum_ideal_tilt_deg', None), ('maximum_acceleration_m_s2', 4.)]:
            bad = dict(metrics); bad[key] = value
            self.assertFalse(meets_policy(bad, 3, 15))

    def test_three_gate_fallback_resolve_preserves_all_crossing_constraints(self):
        request = dict(start=[0, 0, 0], velocity=[.6, .1, 0],
                       waypoints=[[1, .2, 0], [2, 0, .1], [3, .2, 0], [3.5, .2, 0]],
                       durations=[1.25, 1.25, 1.25, 1.])
        result = solve_requests(BINARY, [request])[0]
        self.assertIsNotNone(result)
        np.testing.assert_allclose(np.array(result['samples'])[32::32], request['waypoints'], atol=1e-8)
        np.testing.assert_allclose(result['initial_velocity'], request['velocity'], atol=1e-8)


if __name__ == '__main__': unittest.main()
