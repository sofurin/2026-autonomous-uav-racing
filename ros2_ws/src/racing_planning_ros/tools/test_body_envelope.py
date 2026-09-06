"""Independent corner/rotation checks for the offline envelope diagnostic."""
import itertools
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from body_envelope import projected_intervals, rectangle_budget


class BodyEnvelopeTest(unittest.TestCase):
    def test_level_and_tilted_height(self):
        low, high = projected_intervals([.4, .4, .2], np.eye(3), [0, 0, 0], 0)
        np.testing.assert_allclose(high - low, [.4, .4, .2], atol=1e-12)
        rotation = Rotation.from_euler('x', 15, degrees=True).as_matrix()
        low, high = projected_intervals([.4, .4, .2], rotation, [0, 0, 0], 0)
        self.assertAlmostEqual(high[2] - low[2],
                               .2 * np.cos(np.pi / 12) + .4 * np.sin(np.pi / 12))

    def test_offset_and_oblique_axes_match_all_eight_corners(self):
        rotation = Rotation.from_euler('xyz', [21, -17, 49], degrees=True).as_matrix()
        offset = np.array([.07, -.04, .03])
        corners = (np.array(list(itertools.product([-1, 1], repeat=3))) *
                   [.2, .2, .1] + offset) @ rotation.T
        low, high = projected_intervals([.4, .4, .2], rotation, offset, 0)
        np.testing.assert_allclose(low, corners.min(axis=0), atol=1e-12)
        np.testing.assert_allclose(high, corners.max(axis=0), atol=1e-12)

    def test_angular_bound_contains_sampled_rotations_and_attained_maximum(self):
        nominal = Rotation.from_euler('xyz', [13, -22, 37], degrees=True)
        delta = .27
        offset = [.08, -.03, .02]
        low, high = projected_intervals([.4, .4, .2], nominal.as_matrix(), offset, delta)
        corners = np.array(list(itertools.product([-1, 1], repeat=3))) * [.2, .2, .1] + offset
        rng = np.random.default_rng(208)
        for _ in range(200):
            axis = rng.normal(size=3)
            perturb = Rotation.from_rotvec(axis / np.linalg.norm(axis) * rng.uniform(0, delta))
            rotated = perturb.apply(nominal.apply(corners))
            self.assertTrue(np.all(rotated >= low - 1e-12))
            self.assertTrue(np.all(rotated <= high + 1e-12))
        # Rotate each corner toward each positive gate axis by the allowed angle;
        # one of these explicitly constructed rotations attains each upper bound.
        vectors = nominal.apply(corners)
        for k, target in enumerate(np.eye(3)):
            attained = []
            for v in vectors:
                axis = np.cross(v, target)
                angle = np.arccos(np.clip(v[k] / np.linalg.norm(v), -1, 1))
                rotation = Rotation.from_rotvec(axis / np.linalg.norm(axis) * min(angle, delta))
                attained.append(rotation.apply(v)[k])
            self.assertAlmostEqual(max(attained), high[k])

    def test_invalid_inputs_rejected(self):
        for size, matrix, offset, delta in [
            ([.4, 0, .2], np.eye(3), [0, 0, 0], 0),
            ([.4, .4, .2], np.diag([1, 1, -1]), [0, 0, 0], 0),
            ([.4, .4, .2], np.eye(3) * 1.01, [0, 0, 0], 0),
            ([.4, .4, .2], np.eye(3), [0, np.nan, 0], 0),
            ([.4, .4, .2], np.eye(3), [0, 0, 0], -1),
        ]:
            with self.assertRaises(ValueError):
                projected_intervals(size, matrix, offset, delta)

    def test_budget_retains_errors_and_accounts_for_reference_offset(self):
        polygon = np.array([[-.33, -.08], [.33, -.08], [.33, .08], [-.33, .08]])
        # Old .4 x .4 plane footprint, .16 extra positional error: empty.
        old = rectangle_budget(polygon, [.4, .4], [-.2, -.2], [.2, .2], .16, [0, 0])
        self.assertFalse(old['nonempty'])
        # New height .2 restores .1 half-height; .16 error still deducted.
        new = rectangle_budget(polygon, [.4, .4], [-.2, -.1], [.2, .1], .16, [0, 0])
        self.assertAlmostEqual(new['minimum_width_m'], .04)
        self.assertTrue(new['nonempty'])
        self.assertAlmostEqual(new['target_margin_m'], .02)
        shifted = rectangle_budget(polygon, [.4, .4], [-.2, -.04], [.2, .16], .16, [0, 0])
        self.assertTrue(shifted['nonempty'])
        self.assertLess(shifted['target_margin_m'], 0)
        np.testing.assert_allclose(shifted['center_m'], [0, -.06], atol=1e-12)

    def test_polygon_cannot_be_arbitrarily_unshrunk(self):
        triangle = [[0, 0], [1, 0], [0, 1]]
        with self.assertRaises(ValueError):
            rectangle_budget(triangle, [.4, .4], [-.2, -.1], [.2, .1], .1, [0, 0])

    def test_partial_hypothesis_intersection_preserves_every_model(self):
        # Construct intersection independently from three un-eroded openings.
        centers = np.array([[0, -.05], [0, 0], [0, .05]])
        opening_half = np.array([.6, .35])
        retained_error = .02 + .02 + .05  # pose + tracking + safety
        old_half = np.array([.2, .2])
        old_low = np.max(centers - opening_half + retained_error + old_half, axis=0)
        old_high = np.min(centers + opening_half - retained_error - old_half, axis=0)
        polygon = np.array(list(itertools.product(*zip(old_low, old_high))))
        new_half = np.array([.23, .11])
        extra = .04
        result = rectangle_budget(polygon, 2 * old_half, -new_half, new_half, extra, [0, 0])
        direct_low = np.max(centers - opening_half + retained_error + new_half + extra, axis=0)
        direct_high = np.min(centers + opening_half - retained_error - new_half - extra, axis=0)
        np.testing.assert_allclose(result['widths_m'], direct_high - direct_low, atol=1e-12)


if __name__ == '__main__':
    unittest.main()
