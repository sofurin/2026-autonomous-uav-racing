import unittest
from run_preview_sensitivity import events_for, RESET_KEYS

def pose(sample_ns,receipt_ns):
    return dict(timestamp_sample=sample_ns//1000,receipt_ns=receipt_ns,x=0.,y=0.,z=0.,heading=0.,
                xy_valid=True,z_valid=True,heading_good_for_control=True,dead_reckoning=False,
                **{k:0 for k in RESET_KEYS})
class ReplayEventTest(unittest.TestCase):
    def run_events(self, upper_receipt=1_100_000_000, offset=0.):
        pairs=[dict(id=0,ir_source_ns=1_020_000_000,depth_source_ns=1_020_000_000,
                    ir_receipt_ns=1_030_000_000,depth_receipt_ns=1_040_000_000)]
        telemetry={'/fmu/out/vehicle_local_position_v1':[
            pose(1_000_000_000,1_000_000_000),pose(1_050_000_000,upper_receipt)]}
        rows=[dict(source_sample_index=0,baseline_obstacles=[],supplemental_candidates=[])]
        text,origin=events_for(rows,pairs,telemetry,reference=[0.,0.,0.],yaw=0.,offset_s=offset,
            latency_s=.01,start_ns=0,end_ns=2_000_000_000)
        return text.splitlines(),origin
    def test_waits_for_late_pose_without_injecting_it_before_arrival(self):
        lines,origin=self.run_events()
        f=next(l for l in lines if l.startswith('F ')).split()
        self.assertAlmostEqual(float(f[3]),.08)
        self.assertTrue(lines[-2].startswith('P '));self.assertTrue(lines[-1].startswith('F '))
        self.assertEqual(origin,1_020_000_000)
    def test_depth_arrival_plus_processing_is_not_replaced_by_source_stamp(self):
        lines,_=self.run_events(upper_receipt=1_045_000_000)
        f=next(l for l in lines if l.startswith('F ')).split()
        self.assertAlmostEqual(float(f[2]),0.)
        self.assertAlmostEqual(float(f[3]),.03)
    def test_offset_changes_source_time_not_image_receipt(self):
        lines,_=self.run_events(upper_receipt=1_045_000_000,offset=.01)
        f=next(l for l in lines if l.startswith('F ')).split()
        self.assertAlmostEqual(float(f[2]),.01)
        self.assertAlmostEqual(float(f[3]),.03)
if __name__=='__main__':unittest.main()
