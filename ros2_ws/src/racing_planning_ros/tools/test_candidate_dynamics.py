import unittest
import numpy as np
from audit_candidate_dynamics import piece_dynamics, reconstruct_pieces


class CandidateDynamicsTest(unittest.TestCase):
    def test_constant_velocity_is_level(self):
        coefficients = np.zeros((6, 3)); coefficients[1] = [2, 1, 0]
        result = piece_dynamics(coefficients, 1)
        self.assertAlmostEqual(result['maximum_acceleration_m_s2'], 0)
        self.assertAlmostEqual(result['maximum_ideal_tilt_deg'], 0)

    def test_interior_acceleration_peak_and_physical_time_scaling(self):
        # x''(u)=4u(1-u); both endpoints are zero, interior maximum is one.
        coefficients = np.zeros((6, 3)); coefficients[3, 0] = 2 / 3; coefficients[4, 0] = -1 / 3
        result = piece_dynamics(coefficients, 1)
        self.assertAlmostEqual(result['maximum_acceleration_m_s2'], 1)
        self.assertAlmostEqual(result['maximum_ideal_tilt_deg'], np.degrees(np.arctan(1 / 9.81)))
        self.assertAlmostEqual(piece_dynamics(coefficients, 2)['maximum_acceleration_m_s2'], .25)

    def test_tilt_peak_is_not_acceleration_norm_peak(self):
        # a_x=1, a_z=4u(1-u)-2: acceleration norm and tilt differ generally;
        # compare polynomial extrema with a dense independent evaluation.
        coefficients = np.zeros((6, 3)); coefficients[2] = [.5, 0, -1]
        coefficients[3, 2] = 2 / 3; coefficients[4, 2] = -1 / 3
        result = piece_dynamics(coefficients, 1)
        u = np.linspace(0, 1, 10001)
        expected = np.max(np.degrees(np.arctan2(np.ones_like(u), 9.81 + 4*u*(1-u)-2)))
        self.assertAlmostEqual(result['maximum_ideal_tilt_deg'], expected)

    def test_nonpositive_vertical_thrust_inside_piece_is_unresolved(self):
        coefficients = np.zeros((6, 3)); coefficients[3, 2] = -50 / 6; coefficients[4, 2] = 50 / 12
        result = piece_dynamics(coefficients, 1)
        self.assertFalse(result['upright_model_resolved'])
        self.assertIsNone(result['maximum_ideal_tilt_deg'])

    def test_reconstruction_checks_all_samples(self):
        values = np.array([[u**3, 0, 0] for u in np.linspace(0, 1, 33)])
        pieces = reconstruct_pieces(values, [1])
        self.assertAlmostEqual(piece_dynamics(pieces[0], 1)['maximum_acceleration_m_s2'], 6)
        values[7, 1] = .01
        with self.assertRaises(ValueError): reconstruct_pieces(values, [1])

    def test_bad_duration_and_nonfinite_input_rejected(self):
        for duration in (0, -1, np.nan):
            with self.assertRaises(ValueError): piece_dynamics(np.zeros((6, 3)), duration)
        values = np.zeros((6, 3)); values[1, 0] = np.inf
        with self.assertRaises(ValueError): piece_dynamics(values, 1)

    def test_extrema_cover_dense_independent_samples(self):
        rng = np.random.default_rng(778)
        u = np.linspace(0, 1, 4097)
        for _ in range(30):
            coefficients = rng.normal(scale=.1, size=(6, 3))
            duration = rng.uniform(.8, 2)
            result = piece_dynamics(coefficients, duration)
            a = np.array([sum(k * (k-1) * coefficients[k] * t**(k-2)
                             for k in range(2, 6)) / duration**2 for t in u])
            self.assertGreaterEqual(result['maximum_acceleration_m_s2'] + 1e-8,
                                    np.linalg.norm(a, axis=1).max())
            if result['upright_model_resolved']:
                sampled = np.degrees(np.arctan2(np.linalg.norm(a[:, :2], axis=1), a[:, 2] + 9.81)).max()
                self.assertGreaterEqual(result['maximum_ideal_tilt_deg'] + 1e-7, sampled)


if __name__ == '__main__': unittest.main()
