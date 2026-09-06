"""Actual rolling node: recorded assessment, static synthetic VIO, no flight."""
import json, os, sys, subprocess, time, copy
from pathlib import Path
import yaml
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosidl_runtime_py.set_message import set_message_fields
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt32, String
from racing_interfaces.msg import PartialPassageAssessment as A, PartialPassageMincoShadow as M
from racing_interfaces.msg import GateDetectionArray, GateDetection

assert os.environ.get('ROS_DOMAIN_ID') == '184' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
binary, recording, output = sys.argv[1:]
out=Path(output); out.mkdir(parents=True,exist_ok=True)
package=Path(__file__).resolve().parents[1]
config=yaml.safe_load((package/'config/rolling_minco_shadow_nuc_819312070652.yaml').read_text())['rolling_minco_shadow']['ros__parameters']
config.update(use_sim_time=True,partial_passage_minco_enabled=True)
config['openvins.calibration_id']='synthetic-static-vio-for-recorded-assessment-test'
config['openvins.camera_to_imu_offset_s']=0.
for axis in 'xyz':
    config['openvins.imu_from_camera_depth_optical.translation.'+axis]=0.
    config['openvins.imu_from_camera_depth_optical.rotation.'+axis]=0.
config['openvins.imu_from_camera_depth_optical.rotation.w']=1.
(out/'config.yaml').write_text(yaml.safe_dump({'rolling_minco_shadow':{'ros__parameters':config}}))
original=next(r['message'] for r in json.loads(Path(recording).read_text())
              if r['message']['source_frame_index']==1177 and r['message']['status']==2)
base='/partial_minco_test/'
topics={'/ov_msckf/odomimu':'odom','/perception/gates/detections':'detections',
    '/perception/gates/partial_passage_assessment':'assessment','/offboard_mission/target_epoch':'epoch',
    '/offboard_mission/state':'state','/planning/shadow/partial_passage_minco_result':'result',
    '/planning/shadow/selection':'selection','/planning/shadow/rolling_minco_result':'full_result'}
args=[binary,'--ros-args','--params-file',str(out/'config.yaml')]
for topic,suffix in topics.items():args+=['-r',topic+':='+base+suffix]
log=(out/'node.log').open('w'); process=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT)
rclpy.init(); node=rclpy.create_node('partial_minco_runtime_test')
q=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE)
ap=node.create_publisher(A,base+'assessment',QoSProfile(depth=1,
    reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
op=node.create_publisher(Odometry,base+'odom',q)
ep=node.create_publisher(UInt32,base+'epoch',q); cp=node.create_publisher(Clock,'/clock',q)
sp=node.create_publisher(String,base+'state',q)
fp=node.create_publisher(GateDetectionArray,base+'detections',q)
results=[]
sub=node.create_subscription(M,base+'result',results.append,
    QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
def spin(duration=.06):
    end=time.monotonic()+duration
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
def wait(predicate,seconds=6.):
    end=time.monotonic()+seconds
    while not predicate():
        assert process.poll() is None,'rolling node exited; see node.log'
        assert time.monotonic()<end,'timeout'
        spin(.02)
def clock(ns):
    c=Clock();c.clock.sec,c.clock.nanosec=divmod(ns,10**9);cp.publish(c);spin(.025)
def cleared(m):
    assert m.status!=M.STATUS_CANDIDATE_BUILT
    assert m.shadow_only and m.candidate_only and not m.path_clearance_checked
    assert not m.trajectory_samples and not m.piece_durations_s and not m.world_feasible_polygon
    assert not m.trajectory_content_id_sha256 and not m.source_assessment.feasible_polygon
def publish_odom(ns):
    o=Odometry();o.header.stamp.sec,o.header.stamp.nanosec=divmod(ns,10**9)
    o.header.frame_id='global';o.child_frame_id='imu';o.pose.pose.orientation.w=1.
    op.publish(o);spin(.02)
def send(ns,index,absence=False,odom=True,epoch=1):
    clock(ns); a=A();set_message_fields(a,copy.deepcopy(original))
    a.header.stamp.sec,a.header.stamp.nanosec=divmod(ns,10**9)
    a.source_frame_index=index;a.target_epoch=epoch
    if absence:
        a.status=A.STATUS_NO_REGION;a.region_candidate_count=0;a.feasible_polygon=[]
        for obj in (a.plane_pose.position,a.target_point,a.preferred_point):obj.x=obj.y=obj.z=0.
        a.plane_pose.orientation.x=a.plane_pose.orientation.y=a.plane_pose.orientation.z=a.plane_pose.orientation.w=0.
    if odom:
        o=Odometry();o.header.stamp=a.header.stamp;o.header.frame_id='global';o.child_frame_id='imu'
        o.pose.pose.orientation.w=1.;op.publish(o);spin(.02)
    before=len(results);ap.publish(a)
    wait(lambda:len(results)>before and results[-1].source_frame_index==index)
    return results[-1]
try:
    wait(lambda:node.count_subscribers(base+'assessment')>0)
    clock(10_000_000_000);ep.publish(UInt32(data=1));sp.publish(String(data='gate_search'));spin(.08)
    for index in (1,2):cleared(send(10_000_000_000+index*100_000_000,index))
    positive=send(10_300_000_000,3)
    assert positive.status==M.STATUS_CANDIDATE_BUILT and positive.global_minco_status==0
    assert len(positive.trajectory_samples)==65 and len(positive.trajectory_content_id_sha256)==64
    assert list(positive.source_assessment.assumed_outer_heights_m)==[.9,1.,1.1]
    missing=send(10_400_000_000,4,absence=True,odom=False);cleared(missing)
    restored=send(10_500_000_000,5);assert restored.status==M.STATUS_CANDIDATE_BUILT
    awaiting=send(10_600_000_000,6,odom=False);assert awaiting.status==M.STATUS_AWAITING_ODOMETRY;cleared(awaiting)
    wait(lambda:results[-1].status==M.STATUS_STALE);cleared(results[-1])
    late=[];late_sub=node.create_subscription(M,base+'result',late.append,
        QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    wait(lambda:late);cleared(late[-1]);node.destroy_subscription(late_sub)
    # New epoch cannot inherit the confirmed history or accept old-epoch input.
    clock(11_000_000_000);ep.publish(UInt32(data=2));spin(.06)
    cleared(send(11_100_000_000,7,epoch=1))
    for index in (8,9):cleared(send(11_100_000_000+(index-7)*100_000_000,index,epoch=2))
    assert send(11_400_000_000,10,epoch=2).status==M.STATUS_CANDIDATE_BUILT
    cleared(send(11_400_000_000,10,epoch=2))
    # Three images arrive before their VIO. Preserve their confirmation evidence,
    # but never publish an older image's trajectory after a newer image arrived.
    clock(12_000_000_000);ep.publish(UInt32(data=3));spin(.06)
    for i in (11,12,13):
        m=send(12_100_000_000+(i-11)*100_000_000,i,odom=False,epoch=3)
        assert m.status==M.STATUS_AWAITING_ODOMETRY
    before=len(results)
    for ns in (12_100_000_000,12_200_000_000,12_300_000_000):publish_odom(ns)
    spin(.05)
    built=[m for m in results[before:] if m.status==M.STATUS_CANDIDATE_BUILT]
    assert built and built[-1].source_frame_index==13, 'waiting images lost before VIO arrival'
    assert built[-1].support_samples==3
    assert all(m.source_frame_index==13 for m in built), 'superseded geometry republished'
    # Newest absence must withdraw immediately; delayed VIO cannot revive it.
    cleared(send(12_400_000_000,14,odom=False,epoch=3))
    cleared(send(12_500_000_000,15,absence=True,odom=False,epoch=3))
    before=len(results);publish_odom(12_400_000_000);spin(.04)
    assert all(m.status!=M.STATUS_CANDIDATE_BUILT for m in results[before:])
    # A scope transition discards all pending confirmation evidence.
    cleared(send(12_600_000_000,16,odom=False,epoch=3))
    clock(13_000_000_000);ep.publish(UInt32(data=4));spin(.06)
    before=len(results);publish_odom(12_600_000_000);spin(.04)
    assert all(m.status!=M.STATUS_CANDIDATE_BUILT for m in results[before:])
    for i in (17,18):cleared(send(13_100_000_000+(i-17)*100_000_000,i,epoch=4))
    assert send(13_300_000_000,19,epoch=4).status==M.STATUS_CANDIDATE_BUILT
    # Duplicate pending input must not accumulate confirmation support.
    clock(14_000_000_000);ep.publish(UInt32(data=5));spin(.06)
    cleared(send(14_100_000_000,20,odom=False,epoch=5))
    duplicate=send(14_100_000_000,20,odom=False,epoch=5)
    assert duplicate.status==M.STATUS_REJECTED
    before=len(results);publish_odom(14_100_000_000)
    assert all(m.status!=M.STATUS_CANDIDATE_BUILT for m in results[before:])
    # Expiry applies to a backlog too; late VIO cannot revive cleared history.
    for i in (21,22):cleared(send(14_200_000_000+(i-21)*100_000_000,i,odom=False,epoch=5))
    wait(lambda:results[-1].status==M.STATUS_STALE);cleared(results[-1])
    before=len(results)
    for ns in (14_200_000_000,14_300_000_000):publish_odom(ns)
    spin(.04)
    assert all(m.status!=M.STATUS_CANDIDATE_BUILT for m in results[before:])
    # A fast, acknowledged burst exceeds the bounded wait queue. Keep ROS time
    # fixed and finish inside its steady deadline so this tests capacity, not age.
    clock(15_000_000_000);ep.publish(UInt32(data=6));spin(.06);clock(15_200_000_000)
    burst_start=time.monotonic()
    for offset in range(33):
        a=A();set_message_fields(a,copy.deepcopy(original))
        a.header.stamp.sec,a.header.stamp.nanosec=divmod(15_100_000_000+offset*1_000_000,10**9)
        a.source_frame_index=23+offset;a.target_epoch=6
        before=len(results);ap.publish(a)
        while len(results)==before or results[-1].source_frame_index!=a.source_frame_index:
            assert time.monotonic()-burst_start<.45, 'capacity fixture exceeded steady deadline'
            rclpy.spin_once(node,timeout_sec=.001)
        expected=M.STATUS_AWAITING_ODOMETRY if offset<32 else M.STATUS_REJECTED
        assert results[-1].status==expected, 'bounded queue did not reject overflow'
        cleared(results[-1])
    before=len(results)
    for offset in range(33):publish_odom(15_100_000_000+offset*1_000_000)
    assert all(m.status!=M.STATUS_CANDIDATE_BUILT for m in results[before:])
    # Actual-node cross-stream probe: same gate, two candidates, then a reset.
    clock(16_000_000_000);ep.publish(UInt32(data=7));spin(.06)
    for i in (56,57,58):send(16_100_000_000+(i-56)*100_000_000,i,epoch=7)
    def full_probe(ns,index,count):
        clock(ns);publish_odom(ns)
        b=GateDetectionArray();b.header.stamp.sec,b.header.stamp.nanosec=divmod(ns,10**9)
        b.header.frame_id='camera_depth_optical_frame';b.source_frame_index=index
        b.source_image_width=848;b.source_image_height=480
        b.roi.width=848;b.roi.height=480;b.is_full_frame=True
        b.evaluated_shape_mask=3;b.valid_depth_fraction=1.
        d=GateDetection();d.shape=GateDetection.SHAPE_RECTANGLE
        set_message_fields(d.pose,copy.deepcopy(original['plane_pose']))
        d.measured_outer_width_m=1.6;d.measured_outer_height_m=1.
        d.nominal_opening_width_m=1.2;d.nominal_opening_height_m=.7
        d.detection_quality=.9;d.geometry_confidence=.9;d.plane_rms_m=.01
        b.detections=[copy.deepcopy(d) for _ in range(count)]
        fp.publish(b);spin(.06)
    full_probe(16_300_000_000,58,1)
    full_probe(16_400_000_000,59,1)
    cleared(send(16_425_000_000,60,absence=True,odom=False,epoch=7))
    full_probe(16_450_000_000,61,2)
    full_probe(16_950_000_000,62,1)
    clock(17_000_000_000);ep.publish(UInt32(data=8));spin(.04)
    full_probe(17_100_000_000,63,1)
    logged=(out/'node.log').read_text()
    assert 'stage=partial_full_association status=2 epoch=7 partial_frame=58 full_frame=59' in logged, 'cross-stream unique probe missing'
    assert 'stage=partial_full_association status=3 epoch=7 partial_frame=58 full_frame=61' in logged, 'two full candidates not ambiguous'
    assert 'stage=partial_full_association status=0 epoch=7 partial_frame=0 full_frame=62' in logged, 'expired probe anchor was reused'
    assert 'stage=partial_full_association status=0 epoch=8 partial_frame=0 full_frame=63' in logged, 'probe anchor survived scope reset'
    assert 'stage=partial_region_budget status=1 epoch=7 source_frame=58' in logged, 'narrow region budget check missing'
    assert 'full_frame=59 current_partial=1 partial_budget_status=1' in logged, 'current-region budget not tied to association'
    assert 'full_frame=61 current_partial=0 partial_budget_status=1' in logged, 'historical polygon reported as current'
    assert 'stage=unified_passage_region epoch=7 partial_frame=58 full_frame=58 nominal_status=2 common_rigid_transform=1' in logged, 'same-event common representation missing'
    assert 'stage=unified_passage_region epoch=7 partial_frame=58 full_frame=59 nominal_status=2 common_rigid_transform=0' in logged, 'cross-event transform incorrectly shared'
    assert 'orientation_bounds_complete=0 crossing_authorized=0' in logged
    assert 'uncertainty_checked=0 identity_confirmed=0' in logged
    assert not node.count_publishers('/fmu/in/trajectory_setpoint')
    process.terminate();process.wait(timeout=5);spin(.08)
    config['partial_passage_minco_enabled']=False
    disabled_path=out/'disabled_config.yaml'
    disabled_path.write_text(yaml.safe_dump({'rolling_minco_shadow':{'ros__parameters':config}}))
    disabled_args=args.copy();disabled_args[disabled_args.index('--params-file')+1]=str(disabled_path)
    process=subprocess.Popen(disabled_args,stdout=log,stderr=subprocess.STDOUT)
    wait(lambda:node.count_subscribers(base+'detections')>0)
    assert node.count_subscribers(base+'assessment')==0 and node.count_publishers(base+'result')==0
    report=dict(actual_rolling_node_backend_called=True,recorded_assessment_static_synthetic_vio=True,
        three_observation_confirmation=True,no_region_clears_candidate=True,short_gap_recovers=True,
        missing_odometry_clears_and_expires=True,late_subscriber_cleared=True,
        epoch_reset_and_duplicate_reject=True,disabled_has_no_partial_interfaces=True,
        delayed_vio_retains_three_observations=True,only_latest_geometry_published=True,
        newest_absence_blocks_delayed_candidate=True,pending_scope_reset=True,
        pending_duplicates_rejected=True,pending_backlog_expires=True,
        queue_overflow_clears_without_resurrection=True,
        actual_cross_stream_nominal_probe=True,probe_ambiguity_and_scope_reset=True,
        probe_expiry=True,
        partial_transform_budget_rejects_narrow_region=True,
        historical_region_not_reported_current=True,
        common_nominal_region_for_full_and_partial=True,
        same_event_transform_distinguished_from_cross_event=True,
        no_flight_output=True,path_clearance_checked=False)
    (out/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
finally:
    process.terminate()
    try:process.wait(timeout=5)
    except subprocess.TimeoutExpired:process.kill();process.wait()
    log.close();node.destroy_node();rclpy.shutdown()
