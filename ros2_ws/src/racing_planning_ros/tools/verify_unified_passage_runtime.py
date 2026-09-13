"""Actual unified node: full/partial transitions, one history and one planner."""
import copy,json,os,subprocess,sys,time
from pathlib import Path
import yaml,rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from rosidl_runtime_py.set_message import set_message_fields
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt32,String
from racing_interfaces.msg import PartialPassageAssessment as A,GateDetectionArray as B,GateDetection as D,UnifiedPassageShadow as M
assert os.environ.get('ROS_DOMAIN_ID')=='186' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
binary,recording,output=sys.argv[1:];out=Path(output);out.mkdir(parents=True,exist_ok=True)
package=Path(__file__).resolve().parents[1]
config=yaml.safe_load((package/'config/rolling_minco_shadow_nuc_819312070652.yaml').read_text())['rolling_minco_shadow']['ros__parameters']
config.update(enabled=True,use_sim_time=True)
config['openvins.calibration_id']='synthetic-unified-runtime';config['openvins.camera_to_imu_offset_s']=0.
for k in 'xyz':
    config['openvins.imu_from_camera_depth_optical.translation.'+k]=0.
    config['openvins.imu_from_camera_depth_optical.rotation.'+k]=0.
config['openvins.imu_from_camera_depth_optical.rotation.w']=1.
(out/'config.yaml').write_text(yaml.safe_dump({'unified_passage_shadow':{'ros__parameters':config}}))
recorded_regions=[r['message'] for r in json.loads(Path(recording).read_text()) if r['message']['status']==2]
assert recorded_regions,'recording contains no conditional region fixture'
original=next((m for m in recorded_regions if m['source_frame_index']==1177),recorded_regions[0])
base='/unified_passage_test/'
mapping={'/ov_msckf/odomimu':'odom','/perception/gates/detections':'full',
 '/perception/gates/partial_passage_assessment':'partial','/offboard_mission/target_epoch':'epoch',
 '/offboard_mission/state':'state','/offboard_mission/expected_gate_shape':'shape',
 '/planning/shadow/unified_passage_result':'result'}
args=[binary,'--ros-args','--params-file',str(out/'config.yaml')]
for topic,suffix in mapping.items():args+=['-r',topic+':='+base+suffix]
log=(out/'node.log').open('w');process=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT)
rclpy.init();node=rclpy.create_node('unified_passage_runtime_test');q=QoSProfile(depth=64,reliability=ReliabilityPolicy.RELIABLE)
ap=node.create_publisher(A,base+'partial',QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
bp=node.create_publisher(B,base+'full',q);op=node.create_publisher(Odometry,base+'odom',q)
ep=node.create_publisher(UInt32,base+'epoch',q);sp=node.create_publisher(String,base+'state',q)
shape=node.create_publisher(String,base+'shape',q);cp=node.create_publisher(Clock,'/clock',q)
results=[]
sub=node.create_subscription(M,base+'result',results.append,QoSProfile(depth=256,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
def spin(duration=.035):
    end=time.monotonic()+duration
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)
def wait(fn,seconds=6.):
    end=time.monotonic()+seconds
    while not fn():
        assert process.poll() is None,'node exited; see node.log'
        assert time.monotonic()<end,'timeout'
        spin(.01)
def clock(ns):
    c=Clock();c.clock.sec,c.clock.nanosec=divmod(ns,10**9);cp.publish(c);spin(.02)
def odom(ns):
    o=Odometry();o.header.stamp.sec,o.header.stamp.nanosec=divmod(ns,10**9)
    o.header.frame_id='global';o.child_frame_id='imu';o.pose.pose.orientation.w=1.;op.publish(o);spin(.01)
def cleared(m):
    assert m.status!=M.STATUS_CANDIDATE_BUILT
    assert not m.planned_gates and not m.trajectory_samples and not m.piece_durations_s and not m.trajectory_content_id_sha256
    assert m.shadow_only and m.candidate_only and not m.crossing_authorized and not m.path_clearance_checked
def messages(ns,index,partial,full_count,epoch):
    a=A();set_message_fields(a,copy.deepcopy(original));a.header.stamp.sec,a.header.stamp.nanosec=divmod(ns,10**9)
    a.source_frame_index=index;a.target_epoch=epoch
    b=B();b.header=a.header;b.source_frame_index=index;b.source_image_width=848;b.source_image_height=480
    b.roi.width=848;b.roi.height=480;b.is_full_frame=True;b.evaluated_shape_mask=3;b.valid_depth_fraction=1.
    from scipy.spatial.transform import Rotation
    normal=Rotation.from_quat([original['plane_pose']['orientation'][k] for k in 'xyzw']).apply([0,0,1])
    for i in range(full_count):
        d=D();d.shape=1;set_message_fields(d.pose,copy.deepcopy(original['plane_pose']))
        for j,k in enumerate('xyz'):setattr(d.pose.position,k,getattr(d.pose.position,k)-i*normal[j])
        d.measured_outer_width_m=1.6;d.measured_outer_height_m=1.;d.nominal_opening_width_m=1.2;d.nominal_opening_height_m=.7
        d.plane_rms_m=.01;d.detection_quality=d.geometry_confidence=.9;b.detections.append(d)
    if not partial:
        a.status=A.STATUS_NO_REGION;a.region_candidate_count=0;a.feasible_polygon=[]
        for p in (a.plane_pose.position,a.target_point,a.preferred_point):p.x=p.y=p.z=0.
        a.plane_pose.orientation.x=a.plane_pose.orientation.y=a.plane_pose.orientation.z=a.plane_pose.orientation.w=0.
    return a,b
def send(ns,index,partial,full_count,epoch=1,vio=True):
    clock(ns)
    if vio:odom(ns)
    a,b=messages(ns,index,partial,full_count,epoch);before=len(results)
    # Alternate ordering to prove the two streams are joined by source, not arrival.
    if index%2:ap.publish(a);bp.publish(b)
    else:bp.publish(b);ap.publish(a)
    wait(lambda:len(results)>before and results[-1].source_frame_index==index)
    spin(.035);return results[-1]
try:
    wait(lambda:node.count_subscribers(base+'partial')>0)
    clock(10_000_000_000);ep.publish(UInt32(data=1));sp.publish(String(data='gate_search'));shape.publish(String(data='rectangle'));spin(.06)
    for i in (1,2):cleared(send(10_000_000_000+i*100_000_000,i,True,0))
    first=send(10_300_000_000,3,True,0);assert first.status==M.STATUS_CANDIDATE_BUILT
    identity=first.target_id;assert first.planned_gates[0].support_samples==3
    target=first.planned_gates[0].crossing_target
    # Identity synthetic VIO/extrinsic: the original optical target is also
    # the world target. The first spline knot must use it, not the centroid.
    for k in 'xyz':
        assert abs(getattr(target,k)-original['target_point'][k])<1e-8
        assert abs(getattr(first.trajectory_samples[32],k)-getattr(target,k))<1e-8
    centroid={k:sum(getattr(p,k) for p in first.planned_gates[0].nominal_region)/len(first.planned_gates[0].nominal_region) for k in 'xyz'}
    assert sum((getattr(target,k)-centroid[k])**2 for k in 'xyz')>1e-6
    full=send(10_400_000_000,4,False,1);assert full.status==M.STATUS_CANDIDATE_BUILT
    assert full.target_id==identity and full.planned_gates[0].support_samples==4
    reference=full.planned_gates[0].full_source
    assert reference.version==1 and reference.header==full.header
    assert reference.source_frame_index==4 and len(reference.opening_region)==4
    assert reference.normal_error_rad>0 and reference.in_plane_error_rad<0
    partial=send(10_500_000_000,5,True,0);assert partial.status==M.STATUS_CANDIDATE_BUILT and partial.target_id==identity
    remembered=partial.planned_gates[0].full_source
    assert remembered.version==2 and remembered.header==full.header
    assert remembered.header!=partial.header and remembered.source_frame_index==4
    assert remembered.opening_region==reference.opening_region
    assert remembered.normal_error_rad==reference.normal_error_rad
    assert not partial.planned_gates[0].complete_frame
    assert partial.planned_gates[0].opening_region_version==0
    for i in (6,7,8):two=send(10_000_000_000+i*100_000_000,i,False,2)
    assert len(two.planned_gates)==2 and len(two.trajectory_samples)==97
    for i in (9,10,11):three=send(10_000_000_000+i*100_000_000,i,False,3)
    assert len(three.planned_gates)==3 and len(three.trajectory_samples)==129
    import numpy as np
    from numpy.polynomial import polynomial as poly
    from audit_candidate_dynamics import reconstruct_pieces
    durations=list(three.piece_durations_s)
    pieces=reconstruct_pieces([[getattr(p,k) for k in 'xyz'] for p in three.trajectory_samples],durations)
    gate_speeds=[]
    for i in range(1,len(pieces)):
        for derivative in (0,1,2):
            left=poly.polyval(1,poly.polyder(pieces[i-1],derivative,axis=0))/durations[i-1]**derivative
            right=poly.polyval(0,poly.polyder(pieces[i],derivative,axis=0))/durations[i]**derivative
            assert np.linalg.norm(left-right)<1e-7, 'gate knot PVA discontinuity'
        speed=float(np.linalg.norm(poly.polyval(0,poly.polyder(pieces[i],1,axis=0))/durations[i]))
        assert speed>.05, 'unnecessary stop at an internal gate knot'
        gate_speeds.append(speed)
    both=send(11_200_000_000,12,True,3)
    assert both.target_id==identity and both.planned_gates[0].source_mask==3
    assert both.planned_gates[0].support_samples==12,'same image counted twice'
    fused=both.planned_gates[0];reference=fused.full_source
    assert reference.version==1 and reference.header==both.header
    assert reference.source_frame_index==12 and len(reference.opening_region)==4
    assert reference.normal_error_rad>0 and fused.normal_error_rad<0
    assert fused.opening_region_version==0 and not fused.opening_region
    assert fused.nominal_region!=reference.nominal_region, 'partial restriction was lost'
    # Duplicate image must clear output and support, then recover the same ID.
    duplicate=send(11_200_000_000,12,True,3);cleared(duplicate)
    for i in (13,14,15):recovered=send(10_000_000_000+i*100_000_000,i,True,0)
    assert recovered.status==M.STATUS_CANDIDATE_BUILT and recovered.target_id==identity
    cleared(send(11_600_000_000,16,False,0))
    assert send(11_700_000_000,17,True,0).target_id==identity
    # Unified queue preserves history while three joined images await VIO.
    clock(12_000_000_000);ep.publish(UInt32(data=2));spin(.04)
    for i in (18,19,20):
        m=send(12_100_000_000+(i-18)*100_000_000,i,True,0,epoch=2,vio=False);cleared(m)
    before=len(results)
    for ns in (12_100_000_000,12_200_000_000,12_300_000_000):odom(ns)
    wait(lambda:any(m.status==M.STATUS_CANDIDATE_BUILT for m in results[before:]))
    built=[m for m in results[before:] if m.status==M.STATUS_CANDIDATE_BUILT]
    assert all(m.source_frame_index==20 for m in built)
    assert built[-1].target_id!=identity and built[-1].planned_gates[0].support_samples==3
    clock(13_000_000_000);wait(lambda:results[-1].status==M.STATUS_STALE);cleared(results[-1])
    late=[];ls=node.create_subscription(M,base+'result',late.append,QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    wait(lambda:late);cleared(late[-1]);node.destroy_subscription(ls)
    # A new image's absence must supersede old queued positive geometry.
    clock(14_000_000_000);ep.publish(UInt32(data=3));spin(.03)
    for i in (21,22,23):send(14_100_000_000+(i-21)*100_000_000,i,True,0,epoch=3,vio=False)
    send(14_400_000_000,24,False,0,epoch=3,vio=False);before=len(results)
    for ns in (14_100_000_000,14_200_000_000,14_300_000_000,14_400_000_000):odom(ns)
    spin(.03);assert not any(m.status==M.STATUS_CANDIDATE_BUILT for m in results[before:]);cleared(results[-1])
    # Changing the expected shape clears a current candidate immediately.
    assert send(14_500_000_000,25,True,0,epoch=3).status==M.STATUS_CANDIDATE_BUILT
    shape.publish(String(data='circle'));spin(.04);cleared(results[-1])
    shape.publish(String(data='rectangle'));spin(.03)
    # Same source index with different timestamps is not a join.
    clock(14_600_000_000);odom(14_600_000_000)
    a,b=messages(14_600_000_000,26,True,1,3);b.header=copy.deepcopy(b.header);b.header.stamp.nanosec+=1
    clock(14_600_000_001);ap.publish(a);bp.publish(b);spin(.05)
    assert results[-1].status==M.STATUS_AWAITING_INPUTS;cleared(results[-1])
    # An active gate cannot be replaced by only the following gate.
    for i in (27,28,29):send(14_700_000_000+(i-27)*100_000_000,i,False,2,epoch=3)
    clock(15_000_000_000);odom(15_000_000_000);a,b=messages(15_000_000_000,30,False,2,3)
    b.detections=[b.detections[1]];ap.publish(a);bp.publish(b);spin(.05)
    assert results[-1].status==M.STATUS_MISSING;cleared(results[-1])
    # Two nearby full hypotheses cannot be merged into one partial identity.
    clock(15_100_000_000);odom(15_100_000_000);a,b=messages(15_100_000_000,31,True,1,3)
    b.detections.append(copy.deepcopy(b.detections[0]));b.detections[-1].pose.position.x+=.01
    ap.publish(a);bp.publish(b);spin(.05)
    assert results[-1].status==M.STATUS_AMBIGUOUS;cleared(results[-1])
    # An unmatched input expires and cannot leave a latched path.
    clock(15_200_000_000);a,b=messages(15_200_000_000,32,True,0,3);ap.publish(a);spin(.55)
    assert results[-1].status==M.STATUS_STALE;cleared(results[-1])
    # A bounded VIO wait rejects the 33rd queued event without publishing a path.
    clock(16_000_000_000);ep.publish(UInt32(data=4));spin(.03);before=len(results)
    for i in range(33,66):
        a,b=messages(16_000_000_000+i*1_000_000,i,True,0,4)
        c=Clock();c.clock.sec,c.clock.nanosec=divmod(16_000_000_000+i*1_000_000,10**9);cp.publish(c)
        spin(.003);ap.publish(a);bp.publish(b);spin(.003)
    spin(.04)
    assert any(m.status==M.STATUS_INVALID_INPUT for m in results[before:])
    assert not any(m.status==M.STATUS_CANDIDATE_BUILT for m in results[before:]);cleared(results[-1])
    shape.publish(String(data='invalid-shape'));spin(.03)
    clock(17_000_000_000);ep.publish(UInt32(data=5));spin(.03)
    for i in (66,67,68):
        stamp=17_100_000_000+(i-66)*100_000_000;clock(stamp);odom(stamp)
        a,b=messages(stamp,i,True,0,5);ap.publish(a);bp.publish(b);spin(.03);m=results[-1]
        assert m.status==M.STATUS_INVALID_INPUT;cleared(m)
    shape.publish(String(data='rectangle'));spin(.03)
    for i in (69,70,71):m=send(17_400_000_000+(i-69)*100_000_000,i,True,0,epoch=5)
    assert m.status==M.STATUS_CANDIDATE_BUILT
    # A newer unpaired producer message is not a newer camera assessment.
    # It must not starve a fresh, exactly joined event when delayed VIO arrives.
    send(17_700_000_000,72,True,0,epoch=5,vio=False)
    clock(17_710_000_000)
    absent_a,absent_b=messages(17_710_000_000,73,False,0,5)
    bp.publish(absent_b);spin(.025);before=len(results)
    odom(17_700_000_000);spin(.04)
    completed=[m for m in results[before:] if m.status==M.STATUS_CANDIDATE_BUILT]
    assert any(m.source_frame_index==72 and m.header.stamp.sec==17 and
               m.header.stamp.nanosec==700000000 for m in completed), 'newer unpaired input suppressed completed event'
    # Once the newer pair really establishes absence, its result clears output.
    ap.publish(absent_a);odom(17_710_000_000);spin(.04)
    assert results[-1].status==M.STATUS_MISSING;cleared(results[-1])
    clock(15_000_000_000);spin(.04)
    assert results[-1].status==M.STATUS_INVALID_INPUT;cleared(results[-1])
    assert not node.count_publishers('/fmu/in/trajectory_setpoint')
    process.terminate();process.wait(timeout=5);spin(.04)
    config['enabled']=False;(out/'disabled.yaml').write_text(yaml.safe_dump({'unified_passage_shadow':{'ros__parameters':config}}))
    disabled=args.copy();disabled[disabled.index('--params-file')+1]=str(out/'disabled.yaml')
    process=subprocess.Popen(disabled,stdout=log,stderr=subprocess.STDOUT);spin(.5)
    assert process.poll() is None and node.count_subscribers(base+'partial')==0 and node.count_subscribers(base+'full')==0
    process.terminate();process.wait(timeout=5)
    for override in ('adapter.required_evaluated_shape_mask:=259',
                     'adapter.maximum_image_width_px:=4294967936',
                     'provenance.tracker_source_instance:=-1'):
        process=subprocess.Popen(args+['-p',override],stdout=log,stderr=subprocess.STDOUT)
        assert process.wait(timeout=5)==1,'invalid configuration was accepted: '+override
    report=dict(full_partial_share_identity_and_support=True,same_image_counted_once=True,
      current_full_source_preserved_without_replacing_partial_constraints=True,
      past_full_source_not_retimestamped_as_current=True,
      partial_update_retains_bounded_full_source_reference=True,
      noncentral_partial_target_reaches_minco_knot=True,
      synthetic_three_gate_pva_continuity=True,
      synthetic_three_gate_crossing_speeds_m_s=gate_speeds,
      one_two_three_gate_prefix=True,one_minco_entry=True,duplicate_clears_then_recovers=True,
      missing_region_clears=True,delayed_vio_preserves_support_without_old_plan=True,
      epoch_resets_identity=True,expiry_and_late_subscriber_clear=True,disabled_has_no_sensor_inputs=True,
      newest_absence_supersedes_queued_geometry=True,shape_change_clears=True,
      wrong_stamp_join_rejected=True,next_gate_cannot_replace_target=True,
      nearby_hypotheses_rejected=True,unmatched_input_expires=True,
      queue_overflow_rejected=True,clock_rollback_latches_fault=True,
      invalid_shape_blocks_until_valid_shape=True,
      newer_unpaired_input_does_not_starve_completed_event=True,
      narrowing_and_negative_configuration_rejected=True,
      no_flight_output=True,path_clearance_checked=False)
    (out/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
finally:
    process.terminate()
    try:process.wait(timeout=5)
    except subprocess.TimeoutExpired:process.kill();process.wait()
    log.close();node.destroy_node();rclpy.shutdown()
