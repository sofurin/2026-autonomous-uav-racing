import unittest
import itertools
import numpy as np
from scipy.spatial.transform import Rotation
from swept_gate_envelope import slab_support_margin,check_gate_envelope


class SlabSupportTest(unittest.TestCase):
    def test_continuous_aligned_flight_fits_section_despite_larger_full_projection(self):
        angle=np.deg2rad(10);s=np.sin(angle);c=np.cos(angle)
        path=np.zeros((6,3));path[0]=[-.6,0,.6*np.tan(angle)]
        path[1]=[.5*c,0,-.5*s];path[2]=.5*np.array([9.81*s*c,0,-9.81*s*s])
        gate=np.array([[0.,0.,1.],[1.,0.,0.],[0.,1.,0.]])
        opening=np.array([[-.4,-.125],[.4,-.125],[.4,.125],[-.4,.125]])
        args=([path],[1.],gate,[0,0,0],opening,0.,[0,0,0],0.,0.,0.)
        self.assertEqual(check_gate_envelope(*args)['status'],'envelope_condition_failed')
        self.assertEqual(check_gate_envelope(*args,use_slab_clipped_support=True)['status'],'enclosed')
        # A truly too-short opening still cannot receive a positive certificate.
        narrow=opening.copy();narrow[:,1]*=.5
        self.assertNotEqual(check_gate_envelope([path],[1.],gate,[0,0,0],narrow,0.,[0,0,0],0.,0.,0.,
                                              use_slab_clipped_support=True)['status'],'enclosed')

    def test_bound_is_below_independent_linear_program_section_optimum(self):
        from scipy.optimize import linprog
        rng=np.random.default_rng(325)
        body=np.array(list(itertools.product([-1,1],repeat=3)))*[.2,.2,.1]
        normals=np.array([[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]])
        for _ in range(30):
            vertices=body@Rotation.random(random_state=rng).as_matrix().T
            slab=rng.uniform(.001,.12);c=np.zeros((6,3))
            bound=slab_support_margin(c,0,1,vertices,normals,[-.3]*4,[0.]*4,0.,slab)
            minima=[]
            for edge in normals:
                result=linprog(vertices[:,:2]@edge,A_ub=np.array([vertices[:,2],-vertices[:,2]]),
                    b_ub=[slab,slab],A_eq=np.ones((1,8)),b_eq=[1.],bounds=(0,None),method='highs')
                self.assertTrue(result.success);minima.append(result.fun+.3)
            self.assertLessEqual(bound,min(minima)+1e-8)

    def test_tilted_box_section_excludes_corners_away_from_plane(self):
        # Long box tilted in X/Z: its full X projection exceeds the aperture,
        # while the central plane section fits. This is one instant, not a path.
        theta=np.deg2rad(20)
        corners=np.array(list(itertools.product([-1,1],repeat=3)))*[.1,.2,.4]
        corners=corners@Rotation.from_euler('y',20,degrees=True).as_matrix().T
        c=np.zeros((6,3))
        normals=np.array([[1.,0.],[-1.,0.]])
        result=slab_support_margin(c,0.,1.,corners,normals,[-.13,-.13],[0.,0.],0.,0.)
        self.assertGreater(result,0.)
        self.assertLessEqual(result,.13-.1/np.cos(theta)+1e-8)
        self.assertGreater(result,.01)

    def test_bound_does_not_exclude_actual_rotated_points_in_slab(self):
        rng=np.random.default_rng(187)
        corners=np.array(list(itertools.product([-1,1],repeat=3)))*[.2,.2,.1]
        normals=np.array([[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]])
        c=np.zeros((6,3));c[0]=[.02,-.03,.04];c[1]=[.04,.02,-.08]
        bound=slab_support_margin(c,0.,1.,corners,normals,[-.4]*4,[.02]*4,.1,.03)
        observed=[]
        for _ in range(1000):
            axis=rng.normal(size=3);axis/=np.linalg.norm(axis)
            point=Rotation.from_rotvec(axis*rng.uniform(0,.1)).apply(rng.uniform(-1,1,3)*[.2,.2,.1])
            point+=c[0]+rng.random()*c[1]
            if abs(point[2])<=.03:
                observed.append(min(normals@point[:2]+.4-.02))
        self.assertTrue(observed)
        self.assertLessEqual(bound,min(observed)+1e-8)

    def test_wider_slab_cannot_improve_bound(self):
        corners=np.array(list(itertools.product([-1,1],repeat=3)))*[.2,.2,.1]
        corners=corners@Rotation.from_euler('y',25,degrees=True).as_matrix().T
        c=np.zeros((6,3));normals=np.array([[1.,0.],[-1.,0.]])
        narrow=slab_support_margin(c,0.,1.,corners,normals,[-.3]*2,[.02]*2,.05,.01)
        wide=slab_support_margin(c,0.,1.,corners,normals,[-.3]*2,[.02]*2,.05,1.)
        self.assertGreaterEqual(narrow,wide)


if __name__=='__main__':unittest.main()
