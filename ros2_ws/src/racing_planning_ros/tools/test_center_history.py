import unittest
import numpy as np
from causal_center_history import CenterHistory
from swept_gate_envelope import check_gate_envelope
from causal_center_candidate_search import refine_center_reference


class CenterHistoryTest(unittest.TestCase):
    def test_causal_intersection_contains_common_points_without_dividing_error(self):
        history = CenterHistory()
        key = (0, 1, 'rectangle')
        history.observe(key, 1000000000, 1, [0, 0, 0], .2, np.eye(3))
        result = history.observe(key, 1100000000, 2, [0, .1, 0], .2, np.eye(3))
        np.testing.assert_allclose(result['lower'], [-.2, -.2, -.2], atol=1e-8)
        np.testing.assert_allclose(result['upper'], [.2, .1, .2], atol=1e-8)
        self.assertEqual(result['samples'], 2)
        # Repeated identical observations do not create sqrt(N) confidence.
        repeated = CenterHistory()
        for i in range(5): value = repeated.observe(key, 1000000000+i*30000000, i+1, [0, 0, 0], .2, np.eye(3))
        np.testing.assert_allclose(value['upper']-value['lower'], [.4, .4, .4], atol=1e-8)

    def test_expiry_identity_reset_and_out_of_order(self):
        h = CenterHistory()
        h.observe((0, 1, 'a'), 1000000000, 1, [0, 0, 0], .2, np.eye(3))
        self.assertEqual(h.observe((0, 1, 'a'), 1400000000, 2, [0, .1, 0], .2, np.eye(3))['samples'], 1)
        self.assertEqual(h.observe((1, 2, 'a'), 1450000000, 3, [0, .1, 0], .2, np.eye(3))['samples'], 1)
        with self.assertRaises(ValueError): h.observe((1, 2, 'a'), 1440000000, 4, [0, 0, 0], .2, np.eye(3))

    def test_inconsistent_bounds_withdraw_history(self):
        h = CenterHistory()
        h.observe((0, 1, 'a'), 1000000000, 1, [0, 0, 0], .02, np.eye(3))
        result = h.observe((0, 1, 'a'), 1100000000, 2, [0, .1, 0], .02, np.eye(3))
        self.assertIsNone(result)
        self.assertEqual(h.observe((0, 1, 'a'), 1200000000, 3, [0, .1, 0], .02, np.eye(3))['samples'], 1)

    def test_known_common_center_survives_changing_observation_axes(self):
        from scipy.spatial.transform import Rotation
        rng = np.random.default_rng(429)
        for _ in range(20):
            truth = rng.normal(size=3); history = CenterHistory()
            base = Rotation.random(random_state=rng)
            for i in range(8):
                noise = rng.uniform(-.04, .04, 3); center = truth+noise
                axes = (base*Rotation.from_rotvec(rng.uniform(-.02, .02, 3))).as_matrix()
                bound = history.observe((0, 1, 'a'), 1000000000+i*30000000, i+1,
                                        center, np.linalg.norm(noise)+.01, axes)
                self.assertIsNotNone(bound)
                projection = (truth-center) @ axes
                self.assertTrue(np.all(projection >= bound['lower']))
                self.assertTrue(np.all(projection <= bound['upper']))
                self.assertTrue(all(frame <= i+1 for frame in bound['source_frames']))

    def test_per_edge_errors_keep_the_other_axis_budget(self):
        gate = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
        c = np.zeros((6, 3)); c[0, 0] = -.7; c[1, 0] = 1.4
        opening = np.array([[-.4, -.2], [.4, -.2], [.4, .2], [-.4, .2]])
        args = ([c], [1.], gate, [0, 0, 0], opening, .15, [0, 0, 0], 0., 0., 0.)
        original = check_gate_envelope(*args)
        self.assertEqual(original, check_gate_envelope(*args, edge_position_errors_m=[.15]*4))
        self.assertEqual(original['status'], 'envelope_condition_failed')
        result = check_gate_envelope(*args, edge_position_errors_m=[.01, .15, .01, .15])
        self.assertEqual(result['status'], 'enclosed')
        with self.assertRaises(ValueError): check_gate_envelope(*args, edge_position_errors_m=[.01, .15])

    def test_pending_input_messages_do_not_clear_or_refresh_history(self):
        h = CenterHistory()
        h.observe((0, 1, 'a'), 1000000000, 1, [0, 0, 0], .2, np.eye(3))
        self.assertFalse(h.consume_status(6)); self.assertFalse(h.consume_status(7))
        self.assertEqual(h.last_stamp, 1000000000)
        self.assertEqual(len(h.samples), 1)
        self.assertFalse(h.consume_status(3)); self.assertEqual(h.samples, [])
        with self.assertRaises(ValueError): h.consume_status(20)

    def test_missing_retains_constraints_only_until_original_source_expiry(self):
        h = CenterHistory(); key = (0, 1, 'a')
        h.observe(key, 1000000000, 1, [0, 0, 0], .2, np.eye(3))
        self.assertFalse(h.consume_status(2))
        self.assertEqual(h.last_stamp, 1000000000)
        self.assertEqual(h.observe(key, 1200000000, 3, [0, .1, 0], .2, np.eye(3))['source_frames'], [1, 3])
        self.assertFalse(h.consume_status(2))
        self.assertEqual(h.observe(key, 1600000000, 5, [0, .1, 0], .2, np.eye(3))['source_frames'], [5])
        for status in (0, 3, 4, 5, 8, 9):
            self.assertFalse(h.consume_status(status))
            self.assertEqual(h.samples, [])

    def test_derived_reference_preserves_plane_and_detaches_trajectory_identity(self):
        point = lambda x,y,z: dict(x=x,y=y,z=z)
        message = dict(planned_gates=[dict(plane_pose=dict(position=point(0,0,0)), crossing_target=point(0,0,0),
            nominal_region=[point(0,-.4,-.2),point(0,.4,-.2),point(0,.4,.2),point(0,-.4,.2)])],
            terminal_position=point(1,0,0), trajectory_content_id_sha256='old')
        context = dict(gate_rotation=np.array([[0.,0.,1.],[1.,0.,0.],[0.,1.,0.]]), gate_center=np.zeros(3),
            opening_polygon=np.array([[-.4,-.2],[.4,-.2],[.4,.2],[-.4,.2]]),
            extra_position_error_m=.2, extra_normal_position_error_m=.08)
        constraint = dict(lower=np.array([-.1,-.05,-.12]), upper=np.array([.2,.15,.1]))
        refined, geometry, shift = refine_center_reference(message, context, constraint)
        np.testing.assert_allclose(shift,[0,.05,.05],atol=1e-12)
        np.testing.assert_allclose(geometry['edge_position_errors_m'],[.1,.15,.1,.15],atol=1e-12)
        self.assertEqual(geometry['extra_normal_position_error_m'],.08)
        self.assertEqual(refined['trajectory_content_id_sha256'],'')
        self.assertEqual(message['trajectory_content_id_sha256'],'old')
        self.assertEqual(message['planned_gates'][0]['plane_pose']['position'],point(0,0,0))


if __name__ == '__main__': unittest.main()
