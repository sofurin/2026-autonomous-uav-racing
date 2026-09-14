import unittest
import numpy as np
from audit_aperture_inputs import polygon_inradius, tracking_topup, physical_optical_transform

class AuditGeometry(unittest.TestCase):
    def test_rectangle_inradius_and_reversed_vertices(self):
        p=np.array([[-.33,-.08],[.33,-.08],[.33,.08],[-.33,.08]])
        self.assertAlmostEqual(polygon_inradius(p),.08)
        self.assertAlmostEqual(polygon_inradius(p[::-1]),.08)
    def test_rejects_nonconvex_polygon(self):
        with self.assertRaises(ValueError):polygon_inradius([[0,0],[1,0],[.2,.2],[0,1]])
    def test_tracking_replaces_existing_allowance(self):
        self.assertAlmostEqual(tracking_topup(.16,.02),.14)
        self.assertEqual(tracking_topup(.01,.02),0.)
        with self.assertRaises(ValueError):tracking_topup(.16,-1.)
    def test_optical_calibration_translation_and_pitch(self):
        from scipy.spatial.transform import Rotation
        camera=Rotation.from_quat([-.5,.5,-.5,.5]).as_matrix()
        attitude=Rotation.from_euler('y',20,degrees=True).as_matrix()
        rotation,translation=physical_optical_transform(attitude,np.zeros(3),camera,np.array([.1,0.,0.]))
        expected=attitude@np.array([2.1,0.,0.])
        np.testing.assert_allclose(rotation@np.array([0.,0.,2.])+translation,expected,atol=1e-12)
        self.assertGreater(abs(expected[2]),.7)

if __name__=='__main__':unittest.main()
