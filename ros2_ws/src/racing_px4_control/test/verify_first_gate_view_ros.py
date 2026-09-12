"""Localhost-only ROS contract check; synthetic follower, no hardware claim.

Run with the same ROS overlays as verify_remembered_handoff_ros.py.
RACING_VIEW_CASE: raw_first, shadow_first, mismatch, ambiguous.
All actuator outputs are remapped and automatic arming is disabled.
"""
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool, String, Float64
from geometry_msgs.msg import Vector3Stamped, Point
from sensor_msgs.msg import CameraInfo
from nav_msgs.msg import Odometry
from builtin_interfaces.msg import Time
from px4_msgs.msg import (VehicleLocalPosition, VehicleStatus, EstimatorStatusFlags,
                         VehicleLandDetected, TrajectorySetpoint, VehicleCommand)
from racing_interfaces.msg import GateDetectionArray, GateDetection, UnifiedPassageShadow, UnifiedPassageTrack
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
assert os.environ.get('ROS_DOMAIN_ID') == '199'
case = os.environ.get('RACING_VIEW_CASE', 'raw_first')
assert case in ('raw_first', 'shadow_first', 'mismatch', 'ambiguous')
root = Path(os.environ.get('RACING_VIEW_OUTPUT', '/tmp/racing-first-gate-view')) / case
root.mkdir(parents=True, exist_ok=True)
params = dict(allow_mission_start=True, auto_start=True, allow_arming_command=False,
    enable_gate_alignment=True, enable_gate_crossing=True, enable_planner_three_gate=True,
    planner_controller_aligned_trial=True, planner_continuous_handoff=True,
    planner_first_gate_handoff=True, planner_first_gate_approach=True,
    gate_search_hold_mode=True, smooth_first_gate_capture=False,
    planner_cross_track_feedback=True, planner_max_speed_m_s=1., planner_max_acceleration_m_s2=1.5,
    planner_stopping_clearance_m=.8, gate_cross_clearance_m=.8, planner_tracking_allowance_m=.16,
    planner_camera_to_imu_offset_s=0., planner_camera_translation_imu='[0.0,0.0,0.0]',
    planner_camera_rotation_imu_xyzw='[0.0,0.0,0.0,1.0]', gate_count=3,
    task_sequence='rectangle,rectangle,circle', max_horizontal_distance_m=10.,
    preflight_stable_s=0., warmup_duration_s=0., hover_duration_s=0., phase_timeout_s=30.)
cmd = [os.environ['RACING_OFFBOARD_BINARY'], '--ros-args', '--log-level', 'offboard_mission:=debug']
for k, v in params.items(): cmd += ['-p', f'{k}:={str(v).lower() if isinstance(v, bool) else v}']
for name in ('trajectory_setpoint', 'vehicle_command', 'offboard_control_mode'):
    cmd += ['-r', f'/fmu/in/{name}:=/first_gate_view_test/{name}']
log = (root / 'node.log').open('w')
process = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init()
node = rclpy.create_node('first_gate_view_contract')
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
pubs = {}
def send(cls, topic, msg, qos=q):
    key = (cls, topic)
    if key not in pubs: pubs[key] = node.create_publisher(cls, topic, qos)
    pubs[key].publish(msg)
def stamp(t):
    sec = int(t)
    return Time(sec=sec, nanosec=int((t-sec)*1e9))
state = ''; position = [0., 0., 0.]; velocity = [0., 0., 0.]
events = []; points = []; commands = []; history = []
def on_state(m):
    global state
    if state != m.data: events.append(dict(time=time.time(), state=m.data))
    state = m.data
def on_point(m):
    global position, velocity
    if all(math.isfinite(x) for x in m.position): position = [float(x) for x in m.position]
    velocity = [float(x) if math.isfinite(x) else 0. for x in m.velocity]
    points.append(dict(time=time.time(), p=position[:], v=velocity[:]))
node.create_subscription(String, '/offboard_mission/state', on_state, latched)
node.create_subscription(String, '/offboard_mission/planner_status',
    lambda m: events.append(dict(time=time.time(), planner=m.data)), latched)
node.create_subscription(TrajectorySetpoint, '/first_gate_view_test/trajectory_setpoint', on_point, 10)
node.create_subscription(VehicleCommand, '/first_gate_view_test/vehicle_command', lambda m: commands.append(m.command), 10)
# Create publishers before the one-shot frame so DDS discovery cannot erase the test cue.
for cls, topic, qos in [(UnifiedPassageShadow, '/planning/shadow/unified_passage_result', 10),
        (GateDetectionArray, '/perception/gates/detections', q)]:
    pubs[(cls, topic)] = node.create_publisher(cls, topic, qos)
armed = False; offboard = False; cue_time = None; deferred = None; search_entered = None
try:
    deadline = time.monotonic() + 16.
    while time.monotonic() < deadline:
        assert process.poll() is None, 'controller exited'
        for _ in range(12): rclpy.spin_once(node, timeout_sec=0.)
        now = time.time(); history.append((now, position[:]))
        if state == 'wait_for_arm': armed = True
        if state == 'wait_for_offboard': offboard = True
        send(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', VehicleLocalPosition(
            timestamp=int(now*1e6), timestamp_sample=int(now*1e6),
            x=float(position[0]), y=float(position[1]), z=float(position[2]),
            vx=float(velocity[0]), vy=float(velocity[1]), vz=float(velocity[2]), heading=0.,
            xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True, heading_good_for_control=True))
        send(VehicleStatus, '/fmu/out/vehicle_status_v1', VehicleStatus(pre_flight_checks_pass=True,
            arming_state=2 if armed else 1, nav_state=14 if offboard else 2))
        send(EstimatorStatusFlags, '/fmu/out/estimator_status_flags', EstimatorStatusFlags(cs_ev_pos=True, cs_ev_hgt=True))
        send(VehicleLandDetected, '/fmu/out/vehicle_land_detected', VehicleLandDetected(landed=not armed))
        send(Bool, '/uav/vio_sanity_ok', Bool(data=True), latched)
        send(Float64, '/uav/vio_prediction_error_ratio', Float64(data=0.))
        odom = Odometry(); odom.header.stamp = stamp(now); odom.pose.pose.orientation.w = 1.
        for i in (0, 7, 14): odom.pose.covariance[i] = .001
        send(Odometry, '/ov_msckf/odomimu', odom)
        info = CameraInfo(); info.header.frame_id = 'camera_depth_optical_frame'
        info.header.stamp = stamp(now); info.width = 848; info.height = 480
        info.k = [425.8776, 0., 424.743, 0., 425.8776, 248.156, 0., 0., 1.]
        send(CameraInfo, '/camera/realsense2_camera/depth/camera_info', info)
        # Exactly one full-frame source cannot satisfy the two-source crossing confirmation.
        # It can only authorize a stopping approach with fresh matching guidance.
        if cue_time is not None:
            send(Bool, '/perception/square_gate/guidance_valid', Bool(data=True), 10)
            send(String, '/perception/square_gate/shape', String(data='rectangle'), 10)
            guide = Vector3Stamped(); guide.header.stamp = stamp(now)
            guide.vector.x = -position[1]; guide.vector.y = -1.-position[2]; guide.vector.z = 2.-position[0]
            send(Vector3Stamped, '/perception/square_gate/guidance_error', guide, 10)
            normal = Vector3Stamped(); normal.header.stamp = stamp(now); normal.vector.z = -1.
            send(Vector3Stamped, '/perception/square_gate/normal', normal, 10)
        if state == 'gate_search_hold' and search_entered is None: search_entered = now
        if state == 'gate_search_hold' and cue_time is None and now-search_entered > 1.:
            t, p = next(x for x in reversed(history) if now-x[0] > .06)
            batch = GateDetectionArray(); batch.header.stamp = stamp(t)
            batch.header.frame_id = 'camera_depth_optical_frame'
            batch.source_image_width = 848; batch.source_image_height = 480; batch.is_full_frame = True
            d = GateDetection(); d.shape = 1; d.pose.orientation.y = 1.; d.pose.orientation.w = 0.
            d.pose.position = Point(x=-p[1], y=-1.-p[2], z=2.-p[0])
            d.measured_outer_width_m = 1.6; d.measured_outer_height_m = 1.
            batch.detections = [d]
            shadow = UnifiedPassageShadow(); shadow.header.stamp = stamp(t); shadow.header.frame_id = 'global'
            shadow.status = shadow.STATUS_CANDIDATE_BUILT; shadow.target_id = 2
            g = UnifiedPassageTrack(); g.shape = 1; g.track_id = 2; g.complete_frame = True
            g.plane_pose = copy.deepcopy(d.pose); g.crossing_target = copy.deepcopy(d.pose.position)
            g.crossing_target.x += .26  # The inconsistent proposal from the flight must not replace the geometric anchor.
            for x, y in [(-.33, -.08), (.33, -.08), (.33, .08), (-.33, .08)]:
                g.nominal_region.append(Point(x=d.pose.position.x+x, y=d.pose.position.y+y, z=d.pose.position.z))
            shadow.planned_gates = [g]
            if case == 'mismatch': batch.header.stamp = stamp(t-.01)
            if case == 'ambiguous': batch.detections.append(copy.deepcopy(d))
            if case == 'shadow_first':
                send(UnifiedPassageShadow, '/planning/shadow/unified_passage_result', shadow, 10)
                deferred = (now+.06, GateDetectionArray, '/perception/gates/detections', batch, q)
            else:
                send(GateDetectionArray, '/perception/gates/detections', batch)
                deferred = (now+.06, UnifiedPassageShadow, '/planning/shadow/unified_passage_result', shadow, 10)
            cue_time = now
        if deferred and now >= deferred[0]:
            send(*deferred[1:]); deferred = None
        assert not state.startswith('abort'), state
        if cue_time is not None and now-cue_time > 6.: break
        time.sleep(.015)
    result = dict(case=case, events=events, commands=commands, final_position=position, setpoint_count=len(points))
    (root/'result.json').write_text(json.dumps(result, indent=2))
    (root/'setpoints.json').write_text(json.dumps(points))
    accepted = any(e.get('state') == 'first_gate_approach' for e in events)
    assert 400 not in commands
    assert not any(e.get('state') == 'gate_cross' for e in events)
    assert accepted == (case in ('raw_first', 'shadow_first')), result
    if accepted:
        # Independent pinhole calculation for this front-facing, measured fixture.
        distance = max(.9, .96/((848.-1.-424.743-24.)/425.8776)+.16,
                       .66/((480.-1.-248.156-24.)/425.8776)+.16)
        assert max(p['p'][0] for p in points) <= 2.-distance+.015, result
        assert abs(position[0]-(2.-distance)) < .02, result
    else:
        assert 'first_gate_approach_waiting_for_measured_view' in (root/'node.log').read_text(), result
    print(json.dumps(dict(case=case, accepted=accepted, final_position=position)))
finally:
    node.destroy_node(); rclpy.shutdown()
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try: process.wait(timeout=5.)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=5.)
    log.close()
