import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from swept_gate_envelope import polynomial_bounds, ideal_rotation, check_gate_envelope, attitude_change_bound


def rectangle(width=.8, height=.8):
    return np.array([[-width/2, -height/2], [width/2, -height/2],
                     [width/2, height/2], [-width/2, height/2]])


class SweptGateEnvelopeTest(unittest.TestCase):
    def test_subdivision_limit_is_bounded_and_never_implies_clearance(self):
        gate=np.array([[0.,0.,1.],[1.,0.,0.],[0.,1.,0.]])
        c=np.zeros((6,3));c[0]=[-.5,-.3,0];c[1]=[1.,.6,0]
        args=([c],[1.],gate,[0,0,0],rectangle(),0.,[0,0,0],0.,.02,0.)
        shallow=check_gate_envelope(*args,max_subdivision_depth=0)
        self.assertEqual(shallow['status'],'resolution_limit')
        normal=check_gate_envelope(*args)
        self.assertEqual(normal['status'],'enclosed')
        self.assertEqual(normal,check_gate_envelope(*args,max_subdivision_depth=12))
        narrow=check_gate_envelope([c],[1.],gate,[0,0,0],rectangle(.5,.6),0.,[0,0,0],0.,.02,0.,max_subdivision_depth=16)
        self.assertEqual(narrow['status'],'envelope_condition_failed')
        for invalid in (-1,21,1.5,True):
            with self.assertRaises(ValueError):check_gate_envelope(*args,max_subdivision_depth=invalid)

    def test_polynomial_enclosure_contains_dense_values(self):
        rng = np.random.default_rng(920)
        for degree in range(6):
            c = rng.normal(size=(degree+1, 3))
            low, high = polynomial_bounds(c, .17, .84)
            values = np.polynomial.polynomial.polyval(np.linspace(.17, .84, 1001), c).T
            self.assertTrue(np.all(values >= low))
            self.assertTrue(np.all(values <= high))

    def test_reference_orientation_matches_thrust_and_heading(self):
        a = np.array([1., 2., .3]); yaw = .6
        r = ideal_rotation(a, yaw)
        np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-12)
        thrust = a + [0, 0, 9.81]
        np.testing.assert_allclose(r[:, 2], thrust / np.linalg.norm(thrust))
        self.assertAlmostEqual(np.arctan2(r[1, 0], r[0, 0]), yaw)

    def test_attitude_interval_radius_covers_independent_dense_rotations(self):
        rng = np.random.default_rng(292)
        for _ in range(20):
            acceleration = rng.normal(scale=.7, size=(4, 3))
            duration = rng.uniform(.5, 2.)
            jerk = np.polynomial.polynomial.polyder(acceleration, axis=0)/duration
            lo, hi = .13, .61
            bound = attitude_change_bound(acceleration, jerk, duration, lo, hi)
            self.assertIsNotNone(bound)
            yaw = rng.uniform(-np.pi, np.pi)
            middle = ideal_rotation(np.polynomial.polynomial.polyval((lo+hi)/2, acceleration), yaw)
            for t in np.linspace(lo, hi, 101):
                actual = ideal_rotation(np.polynomial.polynomial.polyval(t, acceleration), yaw)
                angle = Rotation.from_matrix(actual @ middle.T).magnitude()
                self.assertLessEqual(angle, bound)

    def test_full_body_crossing_and_offset(self):
        # Gate normal is world X; local aperture axes are world Y and Z.
        gate = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
        c = np.zeros((6, 3)); c[0, 0] = -.7; c[1, 0] = 1.4
        good = check_gate_envelope([c], [1.], gate, [0, 0, 0], rectangle(), 0.,
                                   [0, 0, 0], 0., .02, 0.)
        self.assertEqual(good['status'], 'enclosed')
        bad = check_gate_envelope([c], [1.], gate, [0, 0, 0], rectangle(.8, .22), 0.,
                                  [0, 0, .05], 0., .02, 0.)
        self.assertEqual(bad['status'], 'envelope_condition_failed')

    def test_center_crossing_alone_can_miss_rear_body_violation(self):
        gate = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
        c = np.zeros((6, 3)); c[0] = [-.5, -.3, 0]; c[1] = [1., .6, 0]
        # At t=.5 the center reaches the designated origin. While the body straddles the
        # plane, its lateral offset is enough to violate this narrow opening.
        opening = np.array([[-.8, -.3], [.25, -.3], [.25, .3], [-.8, .3]])
        result = check_gate_envelope([c], [1.], gate, [0, 0, 0], opening, 0.,
                                     [0, 0, 0], 0., .02, 0.)
        self.assertEqual(result['status'], 'envelope_condition_failed')
        self.assertGreater(result['witness_time_s'], .5)

    def test_work_exhaustion_never_reports_clearance(self):
        gate = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
        c = np.zeros((6, 3)); c[0] = [-.5, -.3, 0]; c[1] = [1., .6, 0]
        result = check_gate_envelope([c], [1.], gate, [0, 0, 0], rectangle(.5, .6), 0.,
                                     [0, 0, 0], 0., .02, 0., max_intervals=1)
        self.assertEqual(result['status'], 'work_limit')
        self.assertFalse(result['crossing_authorized'])

    def test_freefall_and_invalid_geometry_reject(self):
        with self.assertRaises(ValueError): ideal_rotation([0, 0, -9.81], 0)
        c = np.zeros((6, 3))
        with self.assertRaises(ValueError):
            check_gate_envelope([c], [1.], np.eye(3)*2, [0, 0, 0], rectangle(), 0.,
                                [0, 0, 0], 0., .02, 0.)

    def test_measured_body_and_explicit_padding_reproduce_previous_box(self):
        gate = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
        c = np.zeros((6, 3)); c[0, 0] = -.7; c[1, 0] = 1.4
        args = ([c], [1.], gate, [0, 0, 0], rectangle(.8, .22), 0.,
                [0, 0, 0], np.deg2rad(5), .02, 0.)
        old = check_gate_envelope(*args)
        padded = check_gate_envelope(*args, body_dimensions_m=[.33, .33, .15],
                                     body_padding_m=[.035, .035, .025])
        physical = check_gate_envelope(*args, body_dimensions_m=[.33, .33, .15])
        self.assertEqual(old, padded)
        self.assertEqual(old['status'], 'envelope_condition_failed')
        self.assertEqual(physical['status'], 'enclosed')
        self.assertFalse(physical['crossing_authorized'])
        with self.assertRaises(ValueError):
            check_gate_envelope(*args, body_dimensions_m=[.33, .33, 0])
        with self.assertRaises(ValueError):
            check_gate_envelope(*args, body_padding_m=[0, 0, -.025])


if __name__ == '__main__': unittest.main()
