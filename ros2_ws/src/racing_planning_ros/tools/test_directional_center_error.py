"""Independent analytic and sampled checks for an offline error-budget audit."""
import math
import json
from pathlib import Path
import tempfile
import yaml
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from audit_directional_center_error import rotation_displacement_interval, audit
from audit_aperture_conservatism import audit as body_audit
import test_aperture_conservatism as conservatism_fixture


class DirectionalCenterErrorTest(unittest.TestCase):
    def test_along_sightline_is_second_order(self):
        low, high = rotation_displacement_interval([0, 0, 2], [0, 0, 1], .035)
        self.assertAlmostEqual(low, 2 * (math.cos(.035) - 1))
        self.assertAlmostEqual(high, 0.)

    def test_across_sightline_retains_first_order_error(self):
        low, high = rotation_displacement_interval([0, 0, 2], [0, 1, 0], .035)
        self.assertAlmostEqual(low, -2 * math.sin(.035))
        self.assertAlmostEqual(high, 2 * math.sin(.035))

    def test_spherical_cap_includes_axis_when_angle_reaches_it(self):
        p = [math.sin(.01), 0, math.cos(.01)]
        low, high = rotation_displacement_interval(p, [0, 0, 1], .02)
        self.assertAlmostEqual(high, 1 - math.cos(.01))
        self.assertAlmostEqual(low, math.cos(.03) - math.cos(.01))

    def test_zero_and_pi_limits(self):
        self.assertEqual(rotation_displacement_interval([0, 0, 0], [1, 0, 0], .2), (0., 0.))
        self.assertEqual(rotation_displacement_interval([1, 2, 3], [1, 0, 0], 0), (0., 0.))
        low, high = rotation_displacement_interval([1, 2, 3], [1, 0, 0], math.pi)
        self.assertAlmostEqual(low, -math.sqrt(14) - 1)
        self.assertAlmostEqual(high, math.sqrt(14) - 1)

    def test_bounds_cover_random_rotations_without_exceeding_old_ball(self):
        rng = np.random.default_rng(129)
        for _ in range(80):
            p = rng.normal(size=3); axis = rng.normal(size=3); axis /= np.linalg.norm(axis)
            theta = rng.uniform(.001, .4)
            low, high = rotation_displacement_interval(p, axis, theta)
            directions = rng.normal(size=(1000, 3)); directions /= np.linalg.norm(directions, axis=1)[:, None]
            angles = rng.uniform(0, theta, size=1000)
            delta = (Rotation.from_rotvec(directions * angles[:, None]).apply(p) - p) @ axis
            self.assertGreaterEqual(delta.min(), low - 1e-12)
            self.assertLessEqual(delta.max(), high + 1e-12)
            self.assertLessEqual(max(-low, high), np.linalg.norm(p) * theta + 1e-12)

    def test_common_frame_rotation_preserves_interval(self):
        p = np.array([.2, -.4, 2.]); axis = np.array([1., 0., 0.])
        rotation = Rotation.from_rotvec([.3, -.2, 1.]).as_matrix()
        np.testing.assert_allclose(rotation_displacement_interval(p, axis, .035),
                                   rotation_displacement_interval(rotation @ p, rotation @ axis, .035), atol=1e-14)

    def test_invalid_or_unbounded_inputs_are_rejected(self):
        for p, axis, theta in [([1, 2], [1, 0, 0], .1), ([1, 2, float('nan')], [1, 0, 0], .1),
                               ([1, 2, 3], [0, 0, 0], .1), ([1, 2, 3], [2, 0, 0], .1),
                               ([1, 2, 3], [1, 0, 0], -.1), ([1, 2, 3], [1, 0, 0], float('nan')),
                               ([1, 2, 3], [1, 0, 0], math.pi + .1)]:
            with self.assertRaises(ValueError): rotation_displacement_interval(p, axis, theta)


class RecordedJoinTest(unittest.TestCase):
    def fixture(self, root):
        shadows, snapshots = conservatism_fixture.ConservatismAuditTest().inputs(root)
        messages = json.loads(shadows.read_text()); message = messages[0][1]
        message['header'] = dict(stamp=dict(sec=10, nanosec=0))
        message['planned_gates'][0]['center_error_m'] = .17
        shadows.write_text(json.dumps(messages))
        frames = json.loads(snapshots.read_text()); row = frames['frames'][0]
        row['center_error_m'] = .17
        row['source_error_ledger'] = dict(detector_base_m=.08, plane_rms_m=0.,
            transform_translation_m=.02, range_rotation_m=.07, residual_m=0.)
        snapshots.write_text(json.dumps(frames))
        telemetry = root / 'telemetry.json'
        detection = dict(shape=1, is_partial=False, plane_rms_m=0.,
            pose=dict(position=dict(x=0., y=0., z=2.), orientation=dict(x=0., y=0., z=0., w=1.)))
        telemetry.write_text(json.dumps({'/perception/gates/detections': [[10.,
            dict(header=message['header'], detections=[detection])]]}))
        params = {'openvins.transform_rotation_uncertainty_rad': .035,
                  'openvins.transform_translation_uncertainty_m': .02,
                  'adapter.rectangle.center_uncertainty_m': .08}
        for k in 'xyz': params['openvins.imu_from_camera_depth_optical.translation.' + k] = 0.
        for k in 'xyzw': params['openvins.imu_from_camera_depth_optical.rotation.' + k] = .5
        profile = root / 'profile.yaml'; profile.write_text(yaml.safe_dump({'shadow': {'ros__parameters': params}}))
        body = root / 'body.json'
        body.write_text(json.dumps(body_audit(shadows, snapshots, [.4, .4, .2], [.33, .33, .15], [0, 0, 0])))
        return [telemetry, shadows, snapshots, body, profile]

    def test_exact_source_join_preserves_other_reserves(self):
        with tempfile.TemporaryDirectory() as directory:
            result = audit(*self.fixture(Path(directory)))
        self.assertEqual(result['source_publications'], 1)
        d = result['rows'][0]['directional']
        self.assertAlmostEqual(d['height']['total_center_bound_m'], .1 + 2 * math.sin(.035))
        self.assertFalse(result['crossing_authorized'])
        self.assertEqual(result['position_scenarios']['confirmed_snapshot']['0.08']['directional_positive'], 0)

    def test_shifted_raw_source_or_duplicate_batch_is_rejected(self):
        for mode in ('shift', 'duplicate'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as directory:
                paths = self.fixture(Path(directory)); raw = json.loads(paths[0].read_text())
                batch = raw['/perception/gates/detections']
                if mode == 'shift': batch[0][1]['detections'][0]['pose']['position']['x'] += .01
                else: batch.append(batch[0])
                paths[0].write_text(json.dumps(raw))
                with self.assertRaises(ValueError): audit(*paths)

    def test_profile_or_body_provenance_mismatch_is_rejected(self):
        for mode in ('profile', 'body'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as directory:
                paths = self.fixture(Path(directory))
                if mode == 'profile':
                    config = yaml.safe_load(paths[4].read_text())
                    config['shadow']['ros__parameters']['openvins.transform_rotation_uncertainty_rad'] = .04
                    paths[4].write_text(yaml.safe_dump(config))
                else:
                    body = json.loads(paths[3].read_text()); body['input_sha256'][str(paths[1])] = 'wrong'
                    paths[3].write_text(json.dumps(body))
                with self.assertRaises(ValueError): audit(*paths)


if __name__ == '__main__': unittest.main()
