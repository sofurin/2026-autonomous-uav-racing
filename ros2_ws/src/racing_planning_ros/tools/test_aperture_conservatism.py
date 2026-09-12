import json
from pathlib import Path
import tempfile
import unittest

from audit_aperture_conservatism import audit


class ConservatismAuditTest(unittest.TestCase):
    def inputs(self, root):
        gate=dict(shape=1,source_mask=1,complete_frame=True,
                  plane_pose=dict(position=dict(x=2.,y=0.,z=0.),orientation=dict(x=.5,y=.5,z=.5,w=.5)),
                  nominal_region=[dict(x=2.,y=y,z=z) for y,z in [(-.33,-.08),(.33,-.08),(.33,.08),(-.33,.08)]],
                  center_error_m=.1,normal_error_rad=.04,in_plane_error_rad=-1.)
        assessment=dict(assumed_opening_width_m=1.2,assumed_opening_height_m=.7,
                        assumed_plane_body_width_m=.4,assumed_plane_body_height_m=.4,
                        assumed_tracking_error_m=.02,assumed_safety_margin_m=.05)
        message=dict(target_epoch=0,source_frame_index=1,planned_gates=[gate],source_assessment=assessment)
        snapshot=[10.,0.,0.,0.,0.,0.,0.,1.,0.,0.,0.,0.,0.,0.,0.,1.,2.,0.,0.,2.,0.,0.,2.,0.,0.]
        row=dict(receipt_s=10.,epoch=0,frame=1,shape=1,mask=1,frame_snapshot=snapshot,center_error_m=.1)
        a=root/'shadow.json';b=root/'snapshots.json'
        a.write_text(json.dumps([[10.,message]]));b.write_text(json.dumps(dict(frames=[row])))
        return a,b

    def run_audit(self,a,b):
        return audit(a,b,[.4,.4,.2],[.33,.33,.15],[0,0,0])

    def test_analytic_level_box_removes_only_excess_body_erosion(self):
        with tempfile.TemporaryDirectory() as directory:
            a,b=self.inputs(Path(directory));r=self.run_audit(a,b)
        v=r['rows'][0]['variants'];self.assertAlmostEqual(v['confirmed_snapshot']['projected_height_m'],.2)
        self.assertAlmostEqual(v['fixed_plane']['tracking_scenarios']['0.02']['position_region_margin_m'],-.02)
        self.assertAlmostEqual(v['confirmed_snapshot']['tracking_scenarios']['0.02']['position_region_margin_m'],.08)
        self.assertLess(v['confirmed_snapshot']['tracking_scenarios']['0.16']['position_region_margin_m'],0.)
        self.assertFalse(r['crossing_authorized']);self.assertEqual(r['angular_bounds_known'],0)

    def test_geometry_and_source_mismatch_are_rejected(self):
        for mode in ('geometry','source'):
            with tempfile.TemporaryDirectory() as directory:
                a,b=self.inputs(Path(directory));m=json.loads(a.read_text())
                if mode=='geometry':m[0][1]['planned_gates'][0]['nominal_region'][0]['z']-=.02
                else:m[0][1]['planned_gates'][0]['plane_pose']['position']['x']+=.01
                a.write_text(json.dumps(m))
                with self.assertRaises(ValueError):self.run_audit(a,b)

    def test_larger_embedded_tracking_is_not_reduced_by_a_scenario(self):
        with tempfile.TemporaryDirectory() as directory:
            a,b=self.inputs(Path(directory));m=json.loads(a.read_text());g=m[0][1]['planned_gates'][0]
            m[0][1]['source_assessment']['assumed_tracking_error_m']=.03
            for point in g['nominal_region']:
                point['y']*=.32/.33;point['z']*=.07/.08
            a.write_text(json.dumps(m));v=self.run_audit(a,b)['rows'][0]['variants']['confirmed_snapshot']
            self.assertAlmostEqual(v['tracking_scenarios']['0.02']['position_region_margin_m'],.07)


if __name__=='__main__':unittest.main()
