"""Isolated localhost ROS interface test with an ideal reference follower."""
import os, time, json, signal, subprocess, math
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool, String, Float64, UInt32, UInt32MultiArray
from geometry_msgs.msg import Vector3Stamped, Point
import copy
from nav_msgs.msg import Odometry
from px4_msgs.msg import (VehicleLocalPosition, VehicleStatus, EstimatorStatusFlags,
                         VehicleLandDetected, TrajectorySetpoint, VehicleCommand, VehicleAttitude)
from racing_interfaces.msg import GateDetectionArray, GateDetection, UnifiedPassageShadow, UnifiedPassageTrack

assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
assert os.environ.get('ROS_DOMAIN_ID') == '199'
root=Path(os.environ.get("RACING_HANDOFF_TEST_OUTPUT", "/tmp/racing-remembered-handoff-ros"))
root.mkdir(parents=True,exist_ok=True)
independent_mode=os.environ.get('RACING_HANDOFF_INDEPENDENT_APERTURE')=='1'
body_envelope=os.environ.get('RACING_HANDOFF_BODY_ENVELOPE')=='1'
remembered_aperture=os.environ.get('RACING_HANDOFF_REMEMBERED_APERTURE')=='1'
remembered_unknown=os.environ.get('RACING_HANDOFF_REMEMBERED_UNKNOWN')=='1'
if remembered_unknown:assert remembered_aperture
remembered_source_cache={}
remembered_candidate_count=0
missing_opening=os.environ.get('RACING_HANDOFF_MISSING_OPENING')=='1'
physical_pitch=math.radians(10.) if independent_mode else 0.
unknown_aperture=os.environ.get('RACING_HANDOFF_APERTURE_UNKNOWN')=='1'
missing_attitude=os.environ.get('RACING_HANDOFF_MISSING_ATTITUDE')=='1'
wrong_shape=os.environ.get('RACING_HANDOFF_WRONG_SHAPE')=='1'
invalid_attitude=os.environ.get('RACING_HANDOFF_INVALID_ATTITUDE')=='1'
unknown_budget=os.environ.get('RACING_HANDOFF_UNKNOWN_BUDGET')=='1'
invalid_budget=os.environ.get('RACING_HANDOFF_INVALID_BUDGET')=='1'
negative_mode=unknown_aperture or missing_attitude or wrong_shape or invalid_attitude or unknown_budget or invalid_budget or missing_opening or remembered_unknown
if negative_mode:assert independent_mode
ir_supplement_mode=os.environ.get('RACING_HANDOFF_IR_SUPPLEMENT')=='1'
ir_bypass_mode=os.environ.get('RACING_HANDOFF_IR_RECTANGLE_BYPASS')=='1'
candidate_mode=os.environ.get('RACING_HANDOFF_CANDIDATE_APPROACH')=='1'
if ir_supplement_mode:assert not candidate_mode
strict_height=os.environ.get('RACING_HANDOFF_STRICT_HEIGHT')=='1'
no_reacquire=os.environ.get('RACING_HANDOFF_CANDIDATE_NO_REACQUIRE')=='1'
partial_mode=os.environ.get('RACING_HANDOFF_PARTIAL_APPROACH')=='1'
if partial_mode: assert candidate_mode
reject_partial_join=os.environ.get('RACING_HANDOFF_REJECT_PARTIAL_JOIN')=='1'
if reject_partial_join: assert partial_mode and no_reacquire
partial_sources=[]
epoch_seen_at={}
params=dict(allow_mission_start=True, auto_start=True, allow_arming_command=False,
    enable_gate_alignment=True,enable_gate_crossing=True,enable_planner_three_gate=True,
    planner_controller_aligned_trial=True,planner_continuous_handoff=True,planner_remembered_handoff=True,
    planner_candidate_approach=candidate_mode,
    planner_cross_track_feedback=True,planner_max_speed_m_s=1.,planner_max_acceleration_m_s2=1.5,
    planner_stopping_clearance_m=.8,gate_cross_clearance_m=.8,planner_tracking_allowance_m=.16,
    planner_tracking_full_speed_fraction=.6,planner_tracking_hold_fraction=.9,
    planner_camera_to_imu_offset_s=0.,planner_camera_translation_imu='[0.0,0.0,0.0]',
    planner_camera_rotation_imu_xyzw='[0.0,0.0,0.0,1.0]',gate_count=3,
    task_sequence='rectangle,rectangle,circle',max_horizontal_distance_m=10.,
    preflight_stable_s=0.,warmup_duration_s=0.,hover_duration_s=0.,alignment_hold_s=0.,phase_timeout_s=30.)
if independent_mode:
    assert not candidate_mode and not ir_supplement_mode and not ir_bypass_mode
    params.update(planner_controller_aligned_trial=False,planner_independent_aperture=True,
        planner_aperture_geometry_verified=True,planner_first_gate_handoff=True,
        planner_remembered_handoff=False,gate_search_hold_mode=True,smooth_first_gate_capture=False,
        planner_camera_rotation_imu_xyzw="[-0.5,0.5,-0.5,0.5]")
if body_envelope:
    assert independent_mode
    params.update(planner_aperture_body_envelope=True,planner_body_attitude_error_rad=.05,
        planner_gate_half_thickness_m=.03,planner_body_dimensions_m='[0.4,0.4,0.2]')
if remembered_aperture:
    assert independent_mode and body_envelope
    params.update(planner_remembered_aperture_enabled=True,planner_remembered_center_error_m=.005,
        planner_remembered_normal_error_rad=.001,planner_remembered_in_plane_error_rad=.001,
        planner_remembered_error_horizon_s=20.)
if ir_supplement_mode or ir_bypass_mode:
    params.update(planner_supplemental_detections_topic='/perception/gates/preview_detections')
if ir_supplement_mode:params.update(task_sequence='rectangle,circle,circle')
if strict_height:
    assert candidate_mode
    params.update(gate_acquire_hold_s=.4,gate_acquire_evidence_window_s=.6,gate_acquire_min_observations=4)
cmd=[os.environ.get('RACING_OFFBOARD_BINARY','/tmp/three-gate-build/racing_px4_control/offboard_mission'),'--ros-args']
for k,v in params.items():cmd+=['-p',f'{k}:={str(v).lower() if isinstance(v,bool) else v}']
for name in ['trajectory_setpoint','vehicle_command','offboard_control_mode']:
    cmd+=['-r',f'/fmu/in/{name}:=/remembered_test/{name}']
log=(root/'ros_node.log').open('w')
process=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
rclpy.init();node=rclpy.create_node('remembered_handoff_reference_follower')
q=QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
pubs={}
def publisher(cls,topic,qos=q):
    key=(cls,topic)
    if key not in pubs:pubs[key]=node.create_publisher(cls,topic,qos)
    return pubs[key]
def send(cls,topic,msg,qos=q):publisher(cls,topic,qos).publish(msg)
state='';status='';epoch=0;position=[0.,0.,0.];velocity=[0.,0.,0.];armed=False;offboard=False
history=[];events=[];setpoints=[];commands=[];drop=False;adopted=False
brief_view=candidate_mode or os.environ.get('RACING_HANDOFF_BRIEF_VIEW')=='1'
delayed_pose=os.environ.get('RACING_HANDOFF_DELAYED_POSE')=='1'
queue_status=[]
brief_anchor=None;brief_sources=[]
approached=False
def on_state(m):
    global state
    if m.data!=state:events.append(dict(t=time.time(),state=m.data))
    state=m.data
def on_status(m):
    global status,drop,adopted,approached
    if m.data!=status:events.append(dict(t=time.time(),planner=m.data))
    status=m.data
    if status=='remembered_handoff_preparing':drop=True
    if status=='remembered_handoff_executing_gate_2':adopted=True
    if status=='candidate_approach_executing_gate_2':approached=True
    if (candidate_mode or independent_mode) and status=='continuous_handoff_executing_gate_2':adopted=True
def on_epoch(m):
    global epoch
    epoch=m.data
def on_setpoint(m):
    global position,velocity
    if all(math.isfinite(x) for x in m.position):position=[float(x) for x in m.position]
    velocity=[float(x) if math.isfinite(x) else 0. for x in m.velocity]
    setpoints.append(dict(t=time.time(),p=position[:],v=velocity[:],a=[float(x) for x in m.acceleration]))
node.create_subscription(String,'/offboard_mission/state',on_state,latched)
node.create_subscription(String,'/offboard_mission/planner_status',on_status,latched)
node.create_subscription(UInt32,'/offboard_mission/target_epoch',on_epoch,latched)
node.create_subscription(UInt32MultiArray,'/offboard_mission/forward_frame_queue',
    lambda m:queue_status.append(list(m.data)),latched)
node.create_subscription(TrajectorySetpoint,'/remembered_test/trajectory_setpoint',on_setpoint,10)
node.create_subscription(VehicleCommand,'/remembered_test/vehicle_command',lambda m:commands.append(int(m.command)),10)
def stamp(t):
    from builtin_interfaces.msg import Time
    sec=int(t);return Time(sec=sec,nanosec=int((t-sec)*1e9))
try:
    deadline=time.monotonic()+(6. if negative_mode else 25.);index=0
    while time.monotonic()<deadline and epoch<(3 if independent_mode else 2):
        assert process.poll() is None, 'node exited'
        for _ in range(12):rclpy.spin_once(node,timeout_sec=0.)
        now=time.time();history.append((now,position[:]))
        if no_reacquire and (approached or reject_partial_join and epoch==1) and state=='gate_search_hold':break
        if state=='wait_for_arm':armed=True
        if state=='wait_for_offboard':offboard=True
        local_t,local_p=history[-2] if delayed_pose and len(history)>1 else history[-1]
        local=VehicleLocalPosition(timestamp=int(now*1e6),timestamp_sample=int(local_t*1e6),
            x=float(local_p[0]),y=float(local_p[1]),z=float(local_p[2]),
            vx=float(velocity[0]),vy=float(velocity[1]),vz=float(velocity[2]),heading=0.,
            xy_valid=True,z_valid=True,v_xy_valid=True,v_z_valid=True,heading_good_for_control=True)
        send(VehicleLocalPosition,'/fmu/out/vehicle_local_position_v1',local)
        send(VehicleStatus,'/fmu/out/vehicle_status_v1',VehicleStatus(pre_flight_checks_pass=True,
            arming_state=2 if armed else 1,nav_state=14 if offboard else 2))
        send(EstimatorStatusFlags,'/fmu/out/estimator_status_flags',EstimatorStatusFlags(cs_ev_pos=True,cs_ev_hgt=True))
        send(VehicleLandDetected,'/fmu/out/vehicle_land_detected',VehicleLandDetected(landed=not armed))
        send(Bool,'/uav/vio_sanity_ok',Bool(data=True),latched)
        send(Float64,'/uav/vio_prediction_error_ratio',Float64(data=0.))
        if independent_mode and not missing_attitude:
            send(VehicleAttitude,'/fmu/out/vehicle_attitude',VehicleAttitude(timestamp=int(now*1e6),
                timestamp_sample=int(now*1e6),q=[0.,0.,0.,0.] if invalid_attitude else [math.cos(physical_pitch/2.),0.,math.sin(physical_pitch/2.),0.]))
        odom=Odometry();odom.header.stamp=stamp(now);odom.pose.pose.orientation.w=1.
        if independent_mode:
            odom.pose.pose.position.x=position[0];odom.pose.pose.position.y=-position[1];odom.pose.pose.position.z=-position[2]
            odom.pose.pose.orientation.w=math.cos(physical_pitch/2.);odom.pose.pose.orientation.y=-math.sin(physical_pitch/2.)
        for k in [0,7,14]:odom.pose.covariance[k]=.001
        send(Odometry,'/ov_msckf/odomimu',odom)
        # A synthetic field-of-view condition: a new selected observation is
        # available after approaching the higher second gate. This is an
        # interface scenario, not a real-camera visibility prediction. The
        # strict variant exercises a pitched remembered cue and the aircraft
        # acquisition hold (0.4 s), with a narrower synthetic height band.
        visible=epoch==0 or (candidate_mode and approached and not no_reacquire and
                            epoch==1 and abs(position[2]+1.5)<(.10 if strict_height else .30))
        goal=[1.,0.,-1.] if epoch==0 else [3.,.2,-1.5]
        if independent_mode:
            visible=True;goal=[1.+2.*epoch,.30,-1.]
        send(Bool,'/perception/square_gate/guidance_valid',Bool(data=visible),10)
        send(Bool,'/perception/square_gate/centered',Bool(data=not independent_mode),10)
        send(String,'/perception/square_gate/shape',String(data='circle' if independent_mode and epoch==2 else 'rectangle'),10)
        guide=Vector3Stamped();guide.header.stamp=stamp(now)
        guide.vector.x=goal[1]-position[1];guide.vector.y=goal[2]-position[2];guide.vector.z=max(0.,goal[0]-position[0])
        if independent_mode and epoch>0:
            switched=epoch_seen_at.setdefault(epoch,now)
            if now-switched<.12:
                # Deliver a previous-gate image after the new epoch starts.
                # Reception time must not make it eligible to lock the next gate.
                guide.header.stamp=stamp(switched-.20)
                guide.vector.z=0.
        if independent_mode:
            guide.vector.x+=1.;guide.vector.y-=.7  # Deliberately disagreeing legacy guidance must have no authority.
        if visible:send(Vector3Stamped,'/perception/square_gate/guidance_error',guide,10)
        normal=Vector3Stamped();normal.header.stamp=stamp(now);normal.vector.z=-math.cos(.17) if strict_height and epoch==1 else -1.
        if strict_height and epoch==1:normal.vector.y=math.sin(.17)
        if visible:send(Vector3Stamped,'/perception/square_gate/normal',normal,10)
        # Delayed images use the recorded local pose at their source instant.
        old=next((x for x in reversed(history) if now-x[0]>=.04),None)
        if candidate_mode:
            # Put the synthetic image strictly inside a known, already
            # published pose bracket. Exact float timestamps at a local-sample
            # boundary can otherwise land just outside it after ns/us rounding.
            bracket=next(((a,b) for a,b in reversed(list(zip(history,history[1:])))
                          if now-b[0]>=.04 and 0.<b[0]-a[0]<.04),None)
            if bracket:
                a,b=bracket
                old=((a[0]+b[0])*.5,[(x+y)*.5 for x,y in zip(a[1],b[1])])
        if old:
            t,p=old
            shadow=UnifiedPassageShadow();shadow.header.stamp=stamp(t);shadow.header.frame_id='global'
            shadow.status=1;shadow.target_id=epoch+1;shadow.target_epoch=epoch
            gate=UnifiedPassageTrack();gate.track_id=epoch+1;gate.complete_frame=True
            gate.crossing_target.x=goal[1]-p[1];gate.crossing_target.y=goal[2]-p[2];gate.crossing_target.z=goal[0]-p[0]
            gate.plane_pose.orientation.y=1.;gate.plane_pose.orientation.w=0.;shadow.planned_gates=[gate]
            if independent_mode:
                gate.source_mask=1
                gate.shape=2 if epoch==2 or wrong_shape else 1
                gate.plane_pose.position=Point(x=goal[0],y=-goal[1],z=-goal[2])
                # Fixed world gate: camera/body attitude must not rotate its geometry.
                gate.plane_pose.orientation.x=.5;gate.plane_pose.orientation.y=.5
                gate.plane_pose.orientation.z=-.5;gate.plane_pose.orientation.w=-.5
                gate.crossing_target=copy.deepcopy(gate.plane_pose.position)
                c=gate.plane_pose.position
                gate.nominal_region=[Point(x=c.x,y=c.y-x,z=c.z-y) for x,y in [(-.7,-.5),(.7,-.5),(.7,.5),(-.7,.5)]]
                if gate.shape==2:
                    gate.nominal_region=[Point(x=c.x,y=c.y-.7*math.cos(k*2.*math.pi/32.),z=c.z-.7*math.sin(k*2.*math.pi/32.)) for k in range(32)]
                gate.nominal_budget.version=0 if unknown_budget else 1
                gate.nominal_budget.body_width_m=gate.nominal_budget.body_height_m=.4
                gate.nominal_budget.tracking_error_m=-.02 if invalid_budget else .02
                gate.nominal_budget.safety_margin_m=.05
                gate.center_error_m=.02;gate.normal_error_rad=gate.in_plane_error_rad=0.
                gate.error_region_checked=True;gate.error_region_nonempty=not unknown_aperture
                if body_envelope:
                    gate.opening_region_version=0 if missing_opening else 1
                    # Full modeled opening, no body/error erosion. Keep old geometry
                    # only for compatibility/input identity; its empty flag cannot veto this new model.
                    gate.opening_region=[Point(x=c.x,y=c.y-x,z=c.z-y) for x,y in [(-1.,-.85),(1.,-.85),(1.,.85),(-1.,.85)]]
                    if gate.shape==2:
                        gate.opening_region=[Point(x=c.x,y=c.y-math.cos(k*2.*math.pi/32.),z=c.z-math.sin(k*2.*math.pi/32.)) for k in range(32)]
                    gate.error_region_nonempty=False
                gate.crossing_target.y+=.26 if index%2 else 0.  # Identity must not follow this proposal.
                if remembered_aperture:
                    # Every control candidate is partial-only. The cached full
                    # source is older, and its stamp is held across partials.
                    # Refreshes represent separate synthetic full camera events.
                    gate.model_key='synthetic-remembered-opening-v1'
                    shadow.source_frame_index=index
                    assessment=shadow.source_assessment;assessment.header=copy.deepcopy(shadow.header)
                    assessment.header.frame_id='camera_depth_optical_frame'
                    assessment.source_frame_index=index;assessment.target_epoch=epoch;assessment.assessment_only=True
                    assessment.status=assessment.STATUS_CONDITIONAL_REGION if gate.shape==1 else assessment.STATUS_NO_REGION
                    assessment.region_candidate_count=1 if gate.shape==1 else 0
                    source=gate.full_source
                    if epoch not in remembered_source_cache or index%4==0:
                        remembered_source_cache[epoch]=(t-.06,index)
                    source_time,source_index=remembered_source_cache[epoch]
                    source.version=2;source.header.frame_id='global';source.header.stamp=stamp(source_time)
                    source.source_frame_index=source_index;source.shape=gate.shape;source.model_key=gate.model_key
                    source.plane_pose=copy.deepcopy(gate.plane_pose);source.crossing_target=copy.deepcopy(gate.plane_pose.position)
                    source.nominal_region=copy.deepcopy(gate.nominal_region);source.opening_region=copy.deepcopy(gate.opening_region)
                    source.nominal_budget=copy.deepcopy(gate.nominal_budget);source.quality=.9
                    source.center_error_m=.02;source.normal_error_rad=0.
                    source.in_plane_error_rad=-1. if remembered_unknown else 0.
                    source.error_region_checked=True;source.error_region_nonempty=False
                    gate.complete_frame=False;gate.source_mask=2
                    gate.normal_error_rad=gate.in_plane_error_rad=-1.
                    gate.opening_region_version=0;gate.opening_region=[]
                    remembered_candidate_count+=1

            if strict_height and epoch==1:
                gate.plane_pose.orientation.y=0.;gate.plane_pose.orientation.x=math.cos(.085);gate.plane_pose.orientation.w=-math.sin(.085)
            if partial_mode and epoch==1 and not visible:
                gate.complete_frame=False;gate.shape=1;gate.source_mask=2
                gate.error_region_checked=True;gate.error_region_nonempty=False;gate.center_error_m=.1
                gate.crossing_target.y-=.05
                shadow.source_frame_index=index
                assessment=shadow.source_assessment
                assessment.header=shadow.header;assessment.source_frame_index=index
                assessment.target_epoch=epoch;assessment.status=assessment.STATUS_CONDITIONAL_REGION
                assessment.region_candidate_count=1;assessment.assessment_only=True
                if reject_partial_join:assessment.source_frame_index+=1
                send(UnifiedPassageShadow,'/planning/shadow/unified_passage_result',shadow,10)
                partial_sources.append(t)
            elif visible:send(UnifiedPassageShadow,'/planning/shadow/unified_passage_result',shadow,10)
            emit=index%2==0 and not drop
            if brief_view:
                if brief_anchor is None and p[0]>=(.40 if partial_mode else .96):brief_anchor=t
                source_offsets=[0.,.033] if candidate_mode else [0.,.10,.167,.20]
                emit=(not drop and brief_anchor is not None and len(brief_sources)<len(source_offsets) and
                      t-brief_anchor>=source_offsets[len(brief_sources)])
            if emit:
                if delayed_pose and len(history)>1:
                    # Image source is newer than the latest published local
                    # sample, but not in the future. The upper pose arrives
                    # next iteration. Interpolate its actual source position.
                    t=now-.003
                    ta,pa=history[-2];tb,pb=history[-1]
                    u=(t-ta)/(tb-ta)
                    p=[a+u*(b-a) for a,b in zip(pa,pb)]
                batch=GateDetectionArray();batch.header.stamp=stamp(t);batch.header.frame_id='camera_depth_optical_frame'
                batch.source_frame_index=index;batch.source_image_width=640;batch.source_image_height=480
                batch.is_full_frame=True;batch.evaluated_shape_mask=1;batch.valid_depth_fraction=1.
                batch.roi.width=640;batch.roi.height=480
                d=GateDetection();d.shape=1;d.geometry_confidence=.8
                d.pose.position.x=.2-p[1];d.pose.position.y=-1.5-p[2];d.pose.position.z=3.-p[0]
                d.pose.orientation.y=1.;d.pose.orientation.w=0.;batch.detections=[d]
                if strict_height:
                    d.pose.orientation.y=0.;d.pose.orientation.x=math.cos(.085);d.pose.orientation.w=-math.sin(.085)
                # Use the detector's production output, independently of the
                # controller subscription. A private test topic hid a wiring bug.
                if ir_supplement_mode:
                    import copy
                    batch.source_image_width=batch.roi.width=848;batch.evaluated_shape_mask=3
                    d.shape=2;d.detection_quality=.8;d.measured_ring_radius_m=.5
                    d.nominal_opening_radius_m=.5;d.plane_rms_m=.01
                    supplement=copy.deepcopy(batch);supplement.is_full_frame=False;supplement.is_truncated=True
                    batch.detections=[]  # The next target exists only in the supplemental stream.
                    send(GateDetectionArray,'/ir_supplemental_preview/candidates',supplement,10)
                send(GateDetectionArray,'/perception/gates/detections',batch)
                if brief_view:brief_sources.append(t)
        assert not state.startswith('abort'), (state,status)
        index+=1;time.sleep(.015)
    handoff_metrics=None
    if adopted:
        clear=next(e['t'] for e in events if e.get('state')=='post_gate_acquire')
        seam_status='continuous_handoff_executing_gate_2' if candidate_mode or independent_mode else 'remembered_handoff_executing_gate_2'
        seam=next(e['t'] for e in events if e.get('planner')==seam_status)
        window=[s for s in setpoints if clear-.04<=s['t']<=seam+.10]
        assert len(window)>=3, 'missing handoff setpoints'
        handoff_metrics=dict(clear_to_handoff_s=seam-clear,
            minimum_speed_m_s=min(math.dist(s['v'],[0.,0.,0.]) for s in window),
            maximum_position_step_m=max(math.dist(a['p'],b['p']) for a,b in zip(window,window[1:])),
            maximum_velocity_step_m_s=max(math.dist(a['v'],b['v']) for a,b in zip(window,window[1:])))
        if candidate_mode:
            # Partial/strict-height modes check no stop; report the actual velocity
            # valley instead of treating an arbitrary race speed as admission.
            approach=next(e['t'] for e in events if e.get('planner')=='candidate_approach_executing_gate_2')
            handoff_metrics['clear_to_approach_s']=approach-clear
            plane=next(s['t'] for s in setpoints if s['t']>=clear and s['p'][0]>=3.)
            whole_approach=[s for s in setpoints if clear<=s['t']<=plane]
            handoff_metrics['clear_to_second_plane_s']=plane-clear
            handoff_metrics['minimum_forward_to_second_plane_m_s']=min(s['v'][0] for s in whole_approach)
            assert approached and approach-clear<.3, handoff_metrics
            assert handoff_metrics['minimum_speed_m_s']>(.001 if strict_height or partial_mode else .2), handoff_metrics
            assert handoff_metrics['minimum_forward_to_second_plane_m_s']>(.001 if strict_height or partial_mode else .2), handoff_metrics
            if partial_mode:
                # Regression against d233421: 2.165 s handoff, 4.266 s plane,
                # 0.157 m/s forward valley in the same synthetic scenario.
                assert handoff_metrics['clear_to_handoff_s']<1.7, handoff_metrics
                assert handoff_metrics['clear_to_second_plane_s']<4.05, handoff_metrics
                assert handoff_metrics['minimum_forward_to_second_plane_m_s']>.17, handoff_metrics
        else:
            assert handoff_metrics['clear_to_handoff_s']<.3, handoff_metrics
            assert handoff_metrics['minimum_speed_m_s']>.3, handoff_metrics
        assert handoff_metrics['maximum_position_step_m']<.08, handoff_metrics
        assert handoff_metrics['maximum_velocity_step_m_s']<.08, handoff_metrics
        assert not any(e.get('state') in ('gate_search_hold','gate_align') for e in events if clear<e['t']<seam)
    result=dict(adopted=adopted,candidate_approached=approached,completed_gates=epoch,state=state,planner_status=status,
                remembered_aperture=remembered_aperture,remembered_candidate_count=remembered_candidate_count,
                handoff_metrics=handoff_metrics,
                brief_view_sources=brief_sources,partial_source_count=len(partial_sources),
                source_frame_queue=queue_status[-1] if queue_status else [],
                automatic_arm_command_seen=400 in commands,events=events,setpoint_count=len(setpoints))
    (root/'ros_validation.json').write_text(json.dumps(result,indent=2))
    (root/'ros_setpoints.json').write_text(json.dumps(setpoints))
    (root/'ros_input_history.json').write_text(json.dumps(history))
    print(json.dumps(result))
    if remembered_unknown:
        assert remembered_candidate_count>0 and not adopted and epoch==0, result
        assert not any(e.get('state')=='gate_cross' for e in events), result
    elif missing_attitude or wrong_shape or invalid_attitude:
        assert not adopted and epoch==0, result
        assert max(abs(s["p"][0]) for s in setpoints)<.1, result
    elif unknown_aperture or unknown_budget or invalid_budget or missing_opening:
        assert epoch==0 and not adopted and not any(e.get('state')=='gate_cross' for e in events),result
        assert any('aperture_geometry_or_error_budget_unproven' in e.get('planner','') for e in events),result
    elif reject_partial_join:
        assert not approached and not adopted and epoch==1 and state=='gate_search_hold',result
    elif no_reacquire:
        assert approached and not adopted and epoch==1 and state=='gate_search_hold',result
        after=next(e['t'] for e in events if e.get('planner')=='candidate_approach_executing_gate_2')
        assert all(s['p'][0]<=2.10+1e-5 for s in setpoints if s['t']>=after)
    else:
        assert adopted and epoch==(3 if independent_mode else 2), result
    if partial_mode and not reject_partial_join:
        assert len(partial_sources)>=2
        after=next(e['t'] for e in events if e.get('planner')=='candidate_approach_executing_gate_2')
        assert after-brief_sources[-1]>.8, 'full-view candidate was still fresh'
        if no_reacquire:assert abs(position[2]+1.55)<.02, position
        assert 'candidate_approach_evidence=partial' in (root/'ros_node.log').read_text()
        assert any(s['v'][0]>.1 and s['v'][2]<-.02 for s in setpoints if s['t']>=after)
    if brief_view:
        if candidate_mode:
            assert len(brief_sources)==2 and .03<=brief_sources[-1]-brief_sources[0]<.1, brief_sources
        else:
            assert len(brief_sources)==4 and .2<=brief_sources[-1]-brief_sources[0]<.3, brief_sources
    assert 400 not in commands
    if independent_mode and not negative_mode:
        # All three gate centers are Y=.30. The independent route should preserve the
        # straight Y=0 entry instead of centering before each crossing.
        assert max(abs(s['p'][1]) for s in setpoints)<.08, result
    if delayed_pose:
        assert queue_status and queue_status[-1][7]>=4, queue_status[-1:]
finally:
    (root/"ros_events_last.json").write_text(json.dumps(events,indent=2))
    (root/"ros_setpoints.json").write_text(json.dumps(setpoints))
    (root/"ros_input_history.json").write_text(json.dumps(history))
    node.destroy_node();rclpy.shutdown()
    if process.poll() is None:
        os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=5.)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=5.)
    log.close()
