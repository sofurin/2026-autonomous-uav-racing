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
        no_flight_output=True,path_clearance_checked=False)
    (out/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
finally:
    process.terminate()
    try:process.wait(timeout=5)
    except subprocess.TimeoutExpired:process.kill();process.wait()
    log.close();node.destroy_node();rclpy.shutdown()
