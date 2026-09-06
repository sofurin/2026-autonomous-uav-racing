import unittest
import numpy as np
from audit_recorded_crossings import forward_plane_crossings, rectangle_snapshot


class RecordedCrossingTest(unittest.TestCase):
    def test_interpolated_forward_crossing_and_exact_sample(self):
        events = forward_plane_crossings([0., .02], [1., -3.], .1)
        self.assertEqual(events, [(0, 1, .25)])
        self.assertEqual(forward_plane_crossings([0., .02, .04], [1., 0., -1.], .1), [(1, 2, 0.)])

    def test_reverse_tangent_coplanar_and_gap_are_not_forward_crossings(self):
        for values in ([-1., 0., 1.], [1., 0., 1.], [0., 0., 0.]):
            self.assertEqual(forward_plane_crossings([0., .02, .04], values, .1), [])
        self.assertEqual(forward_plane_crossings([0., .2], [1., -1.], .1), [])
        with self.assertRaises(ValueError): forward_plane_crossings([0., 0.], [1., -1.], .1)

    def test_measured_height_and_budget_are_separate(self):
        gate = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
        result = rectangle_snapshot([0, 0, 0], np.eye(3), gate, [0, 0, 0], [1.2, .7], [.33, .33, .15], 0., 0.)
        self.assertAlmostEqual(result['margin_m'], .275)
        self.assertAlmostEqual(result['projected_height_m'], .15)
        budgeted = rectangle_snapshot([0, 0, 0], np.eye(3), gate, [0, 0, 0], [1.2, .7], [.33, .33, .15], .26, 0.)
        self.assertAlmostEqual(budgeted['margin_m'], .015)
        shifted = rectangle_snapshot([0, 0, .1], np.eye(3), gate, [0, 0, 0], [1.2, .7], [.33, .33, .15], 0., 0.)
        self.assertAlmostEqual(shifted['margin_m'], .175)


if __name__ == '__main__': unittest.main()
