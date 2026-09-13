"""ROS batch -> association -> historical aperture -> two-gate MINCO probe; no executor."""
import copy,json,os,subprocess,sys,time
from pathlib import Path
import yaml,rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt32,String
from geometry_msgs.msg import Point,Pose
from racing_interfaces.msg import PartialPassageAssessment as A,PartialPassageAssessmentBatch as P
from racing_interfaces.msg import GateDetectionArray as B,GateDetection as D,UnifiedPassageShadow as M
assert os.environ.get('ROS_DOMAIN_ID')=='186' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
binary,output=sys.argv[1:];out=Path(output);out.mkdir(parents=True,exist_ok=True)
package=Path(__file__).resolve().parents[1]
config=yaml.safe_load((package/'config/rolling_minco_shadow_nuc_819312070652.yaml').read_text())['rolling_minco_shadow']['ros__parameters']
config.update(enabled=True,use_sim_time=True,use_partial_batch=True,course_shapes=['rectangle','rectangle'])
config['openvins.calibration_id']='synthetic-partial-batch';config['openvins.camera_to_imu_offset_s']=0.
for k in 'xyz':
    config['openvins.imu_from_camera_depth_optical.translation.'+k]=0.
    config['openvins.imu_from_camera_depth_optical.rotation.'+k]=0.
config['openvins.imu_from_camera_depth_optical.rotation.w']=1.
(out/'config.yaml').write_text(yaml.safe_dump({'unified_passage_shadow':{'ros__parameters':config}}))
base='/partial_batch_test/'
mapping={'/ov_msckf/odomimu':'odom','/perception/gates/detections':'full',
 '/perception/gates/partial_passage_assessment_batch':'partial','/offboard_mission/target_epoch':'epoch',
 '/offboard_mission/state':'state','/offboard_mission/expected_gate_shape':'shape',
 '/planning/shadow/unified_passage_result':'result'}
args=[binary,'--ros-args','--params-file',str(out/'config.yaml')]
for topic,suffix in mapping.items():args+=['-r',topic+':='+base+suffix]
log=(out/'node.log').open('w');process=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT)
rclpy.init();node=rclpy.create_node('partial_batch_runtime_probe')
q=QoSProfile(depth=64,reliability=ReliabilityPolicy.RELIABLE)
latched=QoSProfile(depth=64,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
ap=node.create_publisher(P,base+'partial',latched);bp=node.create_publisher(B,base+'full',q)
op=node.create_publisher(Odometry,base+'odom',q);ep=node.create_publisher(UInt32,base+'epoch',q)
sp=node.create_publisher(String,base+'state',q);shape=node.create_publisher(String,base+'shape',q)
cp=node.create_publisher(Clock,'/clock',q);results=[]
sub=node.create_subscription(M,base+'result',results.append,latched)
def spin(duration=.04):
    end=time.monotonic()+duration
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)
def wait(fn):
    end=time.monotonic()+8
    while not fn():
        assert process.poll() is None,'node exited'
        assert time.monotonic()<end,'timeout'
        spin(.01)
def clock(ns):
    c=Clock();c.clock.sec,c.clock.nanosec=divmod(ns,10**9);cp.publish(c);spin(.025)
def messages(index,partial=False):
    a=A();a.header.frame_id='camera_depth_optical_frame';a.header.stamp.sec=10
    a.header.stamp.nanosec=index*100_000_000;a.source_frame_index=index;a.target_epoch=0
    a.status=A.STATUS_NO_REGION;a.assessment_only=True;a.model_profile='runtime-assumed'
    a.assumed_outer_width_m=1.6;a.assumed_outer_heights_m=[.9,1.,1.1]
    a.assumed_opening_width_m=1.2;a.assumed_opening_height_m=.7
    a.assumed_plane_body_width_m=a.assumed_plane_body_height_m=.4
    a.assumed_pose_error_m=a.assumed_tracking_error_m=.02;a.assumed_safety_margin_m=.05
    a.max_source_age_s=.5;a.plane_pose.orientation.w=0.
    p=P();p.context=a;b=B();b.header=a.header;b.source_frame_index=index
    b.source_image_width=b.roi.width=640;b.source_image_height=b.roi.height=480
    b.is_full_frame=True;b.evaluated_shape_mask=3;b.valid_depth_fraction=1.
    for i,z in enumerate((2.,4.)):
        if partial:
            r=copy.deepcopy(a);r.status=A.STATUS_CONDITIONAL_REGION;r.region_candidate_count=1
            r.plane_pose.position.z=z;r.plane_pose.orientation.x=1.
            r.preferred_point=Point(x=.2 if i==0 else -.2,z=z);r.target_point=copy.deepcopy(r.preferred_point)
            r.feasible_polygon=[Point(x=x,y=y,z=z) for x,y in ((-.3,.05),(.3,.05),(.3,-.05),(-.3,-.05))]
            p.regions.append(r)
        else:
            d=D();d.shape=1;d.pose.position.z=z;d.pose.orientation.x=1.;d.pose.orientation.w=0.
            d.measured_outer_width_m=1.6;d.measured_outer_height_m=1.
            d.nominal_opening_width_m=1.2;d.nominal_opening_height_m=.7
            d.plane_rms_m=.01;d.detection_quality=d.geometry_confidence=.9;b.detections.append(d)
    p.region_candidate_count=len(p.regions);return p,b
def send(index,partial=False,fault=None):
    ns=10_000_000_000+index*100_000_000;clock(ns)
    o=Odometry();o.header.stamp.sec,o.header.stamp.nanosec=divmod(ns,10**9)
    o.header.frame_id='global';o.child_frame_id='imu';o.pose.pose.orientation.w=1.;op.publish(o);spin(.02)
    p,b=messages(index,partial)
    if fault=='duplicate':p.regions[1]=copy.deepcopy(p.regions[0])
    if fault=='mixed_time':p.regions[1].header=copy.deepcopy(p.regions[1].header);p.regions[1].header.stamp.nanosec+=1
    before=len(results)
    if index%2:ap.publish(p);bp.publish(b)
    else:bp.publish(b);ap.publish(p)
    wait(lambda:len(results)>before and any(m.source_frame_index==index for m in results[before:]))
    spin();return results[-1]
try:
    wait(lambda:node.count_subscribers(base+'partial')>0 and node.count_subscribers(base+'full')>0)
    assert node.count_subscribers('/perception/gates/partial_passage_assessment')==0
    clock(10_000_000_000);ep.publish(UInt32(data=0));sp.publish(String(data='gate_search'))
    shape.publish(String(data='rectangle'));spin(.08)
    for i in (1,2,3):full=send(i)
    assert full.status==M.STATUS_CANDIDATE_BUILT and len(full.planned_gates)==2
    partial=send(4,True)
    assert partial.status==M.STATUS_CANDIDATE_BUILT and len(partial.planned_gates)==2
    for i,g in enumerate(partial.planned_gates):
        assert g.support_samples==4 and g.source_mask==2 and not g.complete_frame
        assert g.full_source.version==2 and g.full_source.header==full.header
        assert g.observation_header==partial.header and g.full_source.source_frame_index==3
        assert abs(g.crossing_target.x-(.2 if i==0 else -.2))<1e-10
        knot=partial.trajectory_samples[(i+1)*32]
        assert sum((getattr(knot,k)-getattr(g.crossing_target,k))**2 for k in 'xyz')<1e-16
    duplicate=send(5,True,'duplicate');assert duplicate.status==M.STATUS_AMBIGUOUS and not duplicate.planned_gates
    mixed=send(6,True,'mixed_time');assert mixed.status==M.STATUS_INVALID_INPUT and not mixed.planned_gates
    assert all(m.shadow_only and not m.crossing_authorized for m in results)
    assert node.count_publishers('/fmu/in/trajectory_setpoint')==0
    report=dict(batch_node_two_gate_candidate=True,each_partial_keeps_own_historical_source=True,
      independent_noncentral_targets_reach_minco_knots=True,same_image_counted_once=True,
      duplicate_regions_rejected=True,mixed_source_time_rejected=True,no_scalar_subscription=True,no_flight_output=True)
    (out/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
finally:
    process.terminate()
    try:process.wait(timeout=5)
    except subprocess.TimeoutExpired:process.kill();process.wait()
    log.close();node.destroy_node();rclpy.shutdown()
