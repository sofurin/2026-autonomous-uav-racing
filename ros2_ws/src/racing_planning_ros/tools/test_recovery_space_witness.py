import unittest
import numpy as np
from recovery_space_witness import (
    DepthScope, DepthEvent, RayStatus, classify_ray, audit_witnesses, swept_box_witnesses,
    quaternion_matrix, possible_frustum_overlap)

SCOPE=DepthScope(1,1,'global','camera','calibration')


def event():
    return DepthEvent(SCOPE,1000000000,1000000000,1010000000,
                      np.zeros(3),np.eye(3),(100.,100.,100.,60.),
                      np.full((120,200),2000,dtype=np.uint16))


class RecoverySpaceWitnessTest(unittest.TestCase):
    def test_farther_depth_supports_a_ray_but_does_not_issue_clearance(self):
        r=audit_witnesses([[0,0,1]],[event()],SCOPE,source_ns=1100000000,decision_ns=1120000000)
        self.assertEqual(len(r),1)
        self.assertTrue(r[0].supported)
        self.assertEqual(r[0].supporting_source_ns,1000000000)
        self.assertFalse(hasattr(r[0],'verified_free'))

    def test_rear_near_and_outside_image_stay_unknown(self):
        for p,reason in [([0,0,-.2],RayStatus.BEHIND),([0,0,.4],RayStatus.NEAR),
                         ([3,0,1],RayStatus.IMAGE),([0,0,3.1],RayStatus.RANGE)]:
            self.assertEqual(classify_ray(p,event()),reason)

    def test_one_depth_hole_cannot_be_filled_from_neighboring_pixels(self):
        e=event();e.depth_mm[60,100]=0
        self.assertEqual(classify_ray([0,0,1],e),RayStatus.DEPTH)

    def test_foreground_return_is_not_misreported_as_a_collision(self):
        e=event();e.depth_mm[:]=900
        self.assertEqual(classify_ray([0,0,1],e),RayStatus.OCCLUDED)

    def test_uncertainty_footprint_must_not_be_clipped_to_image(self):
        self.assertEqual(classify_ray([.98,0,1],event()),RayStatus.IMAGE)

    def test_future_source_and_late_pose_availability_are_excluded(self):
        for source,available in [(1200000000,1210000000),(1000000000,1300000000)]:
            e=event();e.source_ns=e.pose_source_ns=source;e.available_ns=available
            r=audit_witnesses([[0,0,1]],[e],SCOPE,source_ns=1100000000,decision_ns=1250000000)
            self.assertEqual(len(r),1)
            self.assertFalse(r[0].supported)
            self.assertEqual(r[0].reasons,{RayStatus.NO_HISTORY.value:1})

    def test_old_history_and_other_world_cannot_supply_coverage(self):
        other=event();other.scope=DepthScope(1,2,'global','camera','calibration')
        for e,source in [(event(),2000000000),(other,1100000000)]:
            r=audit_witnesses([[0,0,1]],[e],SCOPE,source_ns=source,decision_ns=source+10000000)
            self.assertEqual(len(r),1)
            self.assertFalse(r[0].supported)

    def test_future_payload_does_not_change_causal_result(self):
        future=event();future.source_ns=1200000000;future.available_ns=1210000000
        future.pose_source_ns=0;future.depth_mm=None
        baseline=audit_witnesses([[0,0,1]],[event()],SCOPE,source_ns=1100000000,decision_ns=1250000000)
        with_future=audit_witnesses([[0,0,1]],[event(),future],SCOPE,source_ns=1100000000,decision_ns=1250000000)
        self.assertEqual(baseline,with_future)

    def test_quaternion_direction_and_nonunit_rejection(self):
        rotation=quaternion_matrix([0,0,np.sqrt(.5),np.sqrt(.5)])
        np.testing.assert_allclose(rotation@np.array([1,0,0]),[0,1,0],atol=1e-12)
        with self.assertRaises(ValueError):quaternion_matrix([0,0,0,2])

    def test_geometric_blind_witness_is_independent_of_near_range(self):
        self.assertFalse(possible_frustum_overlap([0,0,-.2],event()))
        self.assertFalse(possible_frustum_overlap([.3,0,.1],event()))
        self.assertTrue(possible_frustum_overlap([0,0,.2],event()))

    def test_possible_frustum_overlap_does_not_claim_depth_support(self):
        e=event();e.depth_mm[:]=0
        self.assertTrue(possible_frustum_overlap([0,0,1],e))
        self.assertEqual(classify_ray([0,0,1],e),RayStatus.DEPTH)
        self.assertTrue(possible_frustum_overlap([0,0,0],e))

    def test_an_earlier_camera_can_supply_a_current_rear_ray(self):
        e=event();e.camera_position=np.array([0.,0.,-1.5])
        r=audit_witnesses([[0,0,-.2]],[e],SCOPE,source_ns=1100000000,decision_ns=1120000000)
        self.assertEqual(len(r),1)
        self.assertTrue(r[0].supported)

    def test_pose_event_mismatch_invalid_rotation_and_bad_depth_are_rejected(self):
        for kind in range(3):
            e=event()
            if kind==0:e.pose_source_ns+=1
            elif kind==1:e.world_from_camera[0,0]=2.
            else:e.depth_mm=e.depth_mm.astype(float)
            with self.assertRaises(ValueError):
                audit_witnesses([[0,0,1]],[e],SCOPE,source_ns=1100000000,decision_ns=1120000000)

    def test_positive_error_and_causal_query_are_mandatory(self):
        for kwargs in [dict(position_error_m=0),dict(depth_error_m=float('nan')),
                       dict(history_ns=0)]:
            with self.assertRaises(ValueError):
                audit_witnesses([[0,0,1]],[event()],SCOPE,source_ns=1100000000,
                                decision_ns=1120000000,**kwargs)
        with self.assertRaises(ValueError):
            audit_witnesses([[0,0,1]],[event()],SCOPE,source_ns=1100000000,decision_ns=1000000000)

    def test_all_witnesses_need_their_own_observation(self):
        r=audit_witnesses([[0,0,1],[0,0,-.2]],[event()],SCOPE,
                          source_ns=1100000000,decision_ns=1120000000)
        self.assertEqual([x.supported for x in r],[True,False])

    def test_larger_error_cannot_repair_unknown_depth(self):
        e=event();e.depth_mm[60,108]=0
        self.assertEqual(classify_ray([0,0,1],e,position_error_m=.01),RayStatus.SUPPORTED)
        self.assertEqual(classify_ray([0,0,1],e,position_error_m=.1),RayStatus.DEPTH)

    def test_swept_body_witnesses_include_rotated_endpoints_and_middle(self):
        rotation=np.array([[0.,-1,0],[1,0,0],[0,0,1]])
        points=swept_box_witnesses(np.array([1.,2,3]),rotation,
                                   np.array([0.,0,-.2]),np.array([.27,.27,.17]))
        self.assertEqual(points.shape,(81,3))
        self.assertTrue(np.any(np.all(np.isclose(points,[1,2,3]),axis=1)))
        self.assertTrue(np.any(np.all(np.isclose(points,[1,2,2.9]),axis=1)))
        self.assertTrue(np.any(np.all(np.isclose(points,[1.27,2.27,2.63]),axis=1)))


if __name__=='__main__':
    unittest.main()
