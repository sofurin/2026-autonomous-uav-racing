import unittest
import numpy as np
from audit_passage_curve import audit_plan

def point(x,y,z):return dict(x=float(x),y=float(y),z=float(z))
def candidate(path,error=0.):
    return dict(piece_durations_s=[1.,1.],trajectory_samples=[point(*path(t)) for t in np.linspace(0,2,65)],
        source_assessment=dict(assumed_pose_error_m=0.),planned_gates=[dict(
            plane_pose=dict(position=point(0,0,0),orientation=dict(x=0.,y=0.,z=0.,w=1.)),
            nominal_region=[point(-.2,-.2,0),point(.2,-.2,0),point(.2,.2,0),point(-.2,.2,0)],
            center_error_m=error,source_mask=1)])

class CurveAuditTests(unittest.TestCase):
    def test_one_crossing_with_and_without_additional_margin(self):
        m=candidate(lambda t:(0,0,1-t))
        report=audit_plan(m);self.assertEqual(report['gates'][0]['contact_count'],1)
        self.assertTrue(report['nominal_contacts_inside']);self.assertTrue(report['position_budget_contacts_inside'])
        m['planned_gates'][0]['center_error_m']=.21
        self.assertFalse(audit_plan(m)['position_budget_contacts_inside'])
    def test_earlier_contact_outside_region_cannot_hide_behind_later_crossing(self):
        # Intended crossing at t=1 is centered. An earlier t=.203 contact lies
        # outside the aperture and between the regular displayed sample times.
        m=candidate(lambda t:(.5*(1-t),0,(t-.203)*(t-1)))
        report=audit_plan(m)
        self.assertEqual(report['gates'][0]['contact_count'],2)
        self.assertFalse(report['nominal_contacts_inside'])
    def test_tangent_contact_and_non_quintic_data_are_not_ignored(self):
        m=candidate(lambda t:(.5*(1-t),0,(t-.203)**2*(t-1)))
        self.assertFalse(audit_plan(m)['nominal_contacts_inside'])
        m['trajectory_samples'][9]['x']+=.1
        with self.assertRaises(ValueError):audit_plan(m)
    def test_coplanar_piece_is_unresolved(self):
        report=audit_plan(candidate(lambda t:(0,0,0)))
        self.assertFalse(report['nominal_contacts_inside'])
        self.assertTrue(report['gates'][0]['coplanar_piece'])
    def test_flat_fourth_order_contact_is_still_a_contact(self):
        report=audit_plan(candidate(lambda t:(.5*(1-t),0,(t-.203)**4*(t-1))))
        self.assertEqual(report['gates'][0]['contact_count'],2)
        self.assertFalse(report['nominal_contacts_inside'])

if __name__=='__main__':unittest.main()
