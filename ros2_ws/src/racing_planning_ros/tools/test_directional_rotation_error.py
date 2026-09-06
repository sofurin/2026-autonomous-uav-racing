import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from directional_rotation_error import rotation_projection_displacement
from swept_gate_envelope import check_gate_envelope


class DirectionalRotationErrorTest(unittest.TestCase):
    def test_parallel_and_perpendicular_closed_forms(self):
        angle = .035
        normal = rotation_projection_displacement([0, 0, 2], [0, 0, 1], angle)
        lateral = rotation_projection_displacement([0, 0, 2], [1, 0, 0], angle)
        self.assertAlmostEqual(normal, 2*(1-np.cos(angle)), places=8)
        self.assertAlmostEqual(lateral, 2*np.sin(angle), places=8)
        self.assertLess(normal, .002)
        self.assertLessEqual(lateral, 2*angle)

    def test_bound_contains_independently_rotated_vectors(self):
        rng = np.random.default_rng(926)
        for _ in range(60):
            v = rng.normal(size=3); axis = rng.normal(size=3); axis /= np.linalg.norm(axis)
            delta = rng.uniform(0, np.pi)
            bound = rotation_projection_displacement(v, axis, delta)
            rotations = rng.normal(size=(100, 3)); rotations /= np.linalg.norm(rotations, axis=1)[:, None]
            rotations *= rng.uniform(0, delta, size=100)[:, None]
            actual = abs((Rotation.from_rotvec(rotations).apply(v)-v) @ axis)
            self.assertTrue(np.all(actual <= bound))
        self.assertEqual(rotation_projection_displacement([0, 0, 0], [1, 0, 0], .1), 0.)
        with self.assertRaises(ValueError): rotation_projection_displacement([1, 2, 3], [2, 0, 0], .1)

    def test_separate_normal_error_preserves_edge_budget(self):
        gate = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
        c = np.zeros((6, 3)); c[0] = [-.5, -.3, 0]; c[1] = [1., .6, 0]
        opening = np.array([[-.5, -.4], [.5, -.4], [.5, .4], [-.5, .4]])
        args = ([c], [1.], gate, [0, 0, 0], opening, .15, [0, 0, 0], 0., 0., 0.)
        old = check_gate_envelope(*args)
        self.assertEqual(old, check_gate_envelope(*args, extra_normal_position_error_m=.15))
        self.assertEqual(old['status'], 'envelope_condition_failed')
        smaller_normal = check_gate_envelope(*args, extra_normal_position_error_m=.01)
        self.assertEqual(smaller_normal['status'], 'enclosed')
        self.assertFalse(smaller_normal['crossing_authorized'])
        with self.assertRaises(ValueError): check_gate_envelope(*args, extra_normal_position_error_m=-.01)

    def test_coordinate_rotation_and_axis_sign_do_not_change_bound(self):
        v = np.array([.3, -.1, 1.6]); axis = np.array([1., 2., 3.]); axis /= np.linalg.norm(axis)
        frame = Rotation.from_rotvec([.3, -.6, .4])
        expected = rotation_projection_displacement(v, axis, .035)
        self.assertAlmostEqual(rotation_projection_displacement(v, -axis, .035), expected, places=12)
        self.assertAlmostEqual(rotation_projection_displacement(frame.apply(v), frame.apply(axis), .035), expected, places=12)


if __name__ == '__main__': unittest.main()
