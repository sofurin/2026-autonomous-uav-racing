"""Localhost-only rolling 1 -> 2 -> 3 gate execution with partial current images."""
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
from std_msgs.msg import Bool, String, Float64, UInt32
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from builtin_interfaces.msg import Time
from px4_msgs.msg import (VehicleLocalPosition, VehicleStatus, EstimatorStatusFlags,
                         VehicleLandDetected, TrajectorySetpoint, VehicleCommand, VehicleAttitude)
from racing_interfaces.msg import UnifiedPassageShadow, UnifiedPassageTrack

assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
assert os.environ.get("ROS_DOMAIN_ID") == "198"
out = Path(os.environ.get("JOINT_TEST_OUTPUT", "/tmp/joint-execution-ros"))
out.mkdir(parents=True, exist_ok=True)
binary = Path(os.environ.get("JOINT_BUILD", "/tmp/aperture-budget-build/control"))
fixtures = json.loads(subprocess.check_output([str(binary / "dump_joint_trajectory_fixture")]))
bad_hash = os.environ.get("JOINT_TEST_BAD_HASH") == "1"
unknown_direction = os.environ.get("JOINT_TEST_UNKNOWN_DIRECTION") == "1"
historical_future = os.environ.get("JOINT_TEST_HISTORICAL_FUTURE") == "1"
future_time = os.environ.get("JOINT_TEST_FUTURE_TIME") == "1"
negative = bad_hash or unknown_direction or future_time
same_image = os.environ.get("JOINT_TEST_SAME_IMAGE") == "1"
late = os.environ.get("JOINT_TEST_LATE_GATE") == "1"
params = dict(allow_mission_start=True, auto_start=True, allow_arming_command=False,
              enable_gate_alignment=True, enable_gate_crossing=True, enable_planner_three_gate=True,
              planner_joint_execution=True, planner_independent_aperture=True,
              planner_aperture_geometry_verified=True, gate_search_hold_mode=True,
              planner_aperture_body_envelope=True, planner_body_attitude_error_rad=.02,
              planner_gate_half_thickness_m=.03, planner_body_dimensions_m="[0.4,0.4,0.2]",
              planner_remembered_aperture_enabled=True, planner_remembered_center_error_m=.005,
              planner_remembered_normal_error_rad=.001, planner_remembered_in_plane_error_rad=.001,
              planner_remembered_error_horizon_s=20.,
              planner_max_speed_m_s=2., planner_max_acceleration_m_s2=2.,
              planner_stopping_clearance_m=1., planner_tracking_allowance_m=.16,
              planner_tracking_full_speed_fraction=.6, planner_tracking_hold_fraction=.9,
              planner_camera_to_imu_offset_s=0., planner_camera_translation_imu="[0.0,0.0,0.0]",
              planner_camera_rotation_imu_xyzw="[-0.5,0.5,-0.5,0.5]",
              gate_count=3, task_sequence="rectangle,rectangle,circle",
              max_horizontal_distance_m=12., preflight_stable_s=0., warmup_duration_s=0.,
              hover_duration_s=0., phase_timeout_s=30., gate_search_timeout_s=10.)
cmd = [str(binary / "offboard_mission"), "--ros-args"]
for k, v in params.items():
    cmd += ["-p", f"{k}:={str(v).lower() if isinstance(v, bool) else v}"]
for topic in ("trajectory_setpoint", "vehicle_command", "offboard_control_mode"):
    cmd += ["-r", f"/fmu/in/{topic}:=/joint_test/{topic}"]
log = (out / "node.log").open("w")
process = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init()
node = rclpy.create_node("joint_execution_reference_follower")
best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
publishers = {}
state, status, epoch = "", "", 0
position, velocity = [0., .2, 0.], [0., 0., 0.]
events, setpoints, commands, history, prefixes = [], [], [], [], []
flight_start = None
second_visible_at = None
cache = {}

def send(cls, topic, msg, qos=best):
    key = (cls, topic)
    if key not in publishers:
        publishers[key] = node.create_publisher(cls, topic, qos)
    publishers[key].publish(msg)

def stamp(t):
    sec = int(t)
    return Time(sec=sec, nanosec=int((t-sec)*1e9))

def on_state(m):
    global state, flight_start
    if m.data != state:
        events.append(dict(t=time.time(), state=m.data))
    state = m.data
    if state == "gate_cross" and flight_start is None:
        flight_start = time.time()

def on_status(m):
    global status
    if status != m.data:
        events.append(dict(t=time.time(), planner=m.data))
    status = m.data

def on_epoch(m):
    global epoch
    if epoch != m.data:
        events.append(dict(t=time.time(), epoch=int(m.data), speed=math.dist(velocity, [0.,0.,0.])))
    epoch = int(m.data)

def on_setpoint(m):
    global position, velocity
    if not all(math.isfinite(v) for v in m.position):
        return
    position = [float(v) for v in m.position]
    velocity = [float(v) if math.isfinite(v) else 0. for v in m.velocity]
    setpoints.append(dict(t=time.time(), p=position[:], v=velocity[:]))

node.create_subscription(String, "/offboard_mission/state", on_state, latched)
node.create_subscription(String, "/offboard_mission/planner_status", on_status, latched)
node.create_subscription(UInt32, "/offboard_mission/target_epoch", on_epoch, latched)
node.create_subscription(TrajectorySetpoint, "/joint_test/trajectory_setpoint", on_setpoint, 10)
node.create_subscription(VehicleCommand, "/joint_test/vehicle_command", lambda m: commands.append(m.command), 10)
armed = offboard = False
result = {}
try:
    deadline = time.monotonic() + (6. if negative else 25.)
    index = 0
    while time.monotonic() < deadline and epoch < 3:
        assert process.poll() is None, "control node exited"
        for _ in range(16):
            rclpy.spin_once(node, timeout_sec=0.)
        now = time.time()
        history.append(now)
        armed = armed or state == "wait_for_arm"
        offboard = offboard or state == "wait_for_offboard"
        local = VehicleLocalPosition(timestamp=int(now*1e6), timestamp_sample=int(now*1e6),
                    x=float(position[0]), y=float(position[1]), z=float(position[2]),
                    vx=float(velocity[0]), vy=float(velocity[1]), vz=float(velocity[2]), heading=0.,
                    xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True, heading_good_for_control=True)
        send(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1", local)
        send(VehicleStatus, "/fmu/out/vehicle_status_v1", VehicleStatus(pre_flight_checks_pass=True,
                    arming_state=2 if armed else 1, nav_state=14 if offboard else 2))
        send(EstimatorStatusFlags, "/fmu/out/estimator_status_flags", EstimatorStatusFlags(cs_ev_pos=True, cs_ev_hgt=True))
        send(VehicleLandDetected, "/fmu/out/vehicle_land_detected", VehicleLandDetected(landed=not armed))
        send(Bool, "/uav/vio_sanity_ok", Bool(data=True), latched)
        send(Float64, "/uav/vio_prediction_error_ratio", Float64(data=0.))
        send(VehicleAttitude, "/fmu/out/vehicle_attitude",
             VehicleAttitude(timestamp=int(now*1e6), timestamp_sample=int(now*1e6), q=[1.,0.,0.,0.]))
        odom = Odometry()
        odom.header.stamp = stamp(now)
        odom.pose.pose.orientation.w = 1.
        odom.pose.pose.position = Point(x=position[0], y=-position[1], z=-position[2])
        for k in (0,7,14):
            odom.pose.covariance[k] = .001
        send(Odometry, "/ov_msckf/odomimu", odom)
        # Separate synthetic complete camera events precede the current partial.
        if late and epoch==1 and second_visible_at is None:
            second_visible_at=now
        emit=(flight_start is None or now-flight_start<2.) if not late else (
            epoch==0 or second_visible_at is not None and now-second_visible_at<1.)
        if len(history) >= 8 and index % 3 == 0 and emit:
            source = history[-4]
            count = 1 if flight_start is None or now-flight_start < .6 else 2 if now-flight_start < 1.3 else 3
            if late:count=1 if epoch==0 else 3-epoch
            m = UnifiedPassageShadow()
            for k, value in fixtures[count-1].items():
                if k == "spline_translation_controls":
                    value = [Point(**{axis:float(v) for axis,v in p.items()}) for p in value]
                elif k in ("spline_yaw_controls", "piece_durations_s"):
                    value = [float(v) for v in value]
                setattr(m, k, value)
            if bad_hash:
                m.spline_translation_controls[0].x += .01
            m.header.stamp = stamp(source)
            m.header.frame_id = "global"
            m.status = m.STATUS_CANDIDATE_BUILT
            m.target_epoch = epoch
            m.target_id = epoch+1
            m.source_frame_index = index
            m.shadow_only = m.candidate_only = True
            a = m.source_assessment
            a.header = copy.deepcopy(m.header)
            a.header.frame_id = "camera_depth_optical_frame"
            a.source_frame_index = index
            a.target_epoch = epoch
            a.assessment_only = True
            a.status = a.STATUS_CONDITIONAL_REGION
            a.region_candidate_count = 1
            for i in range(count):
                g = UnifiedPassageTrack()
                g.track_id = epoch+i+1
                g.support_samples = 3
                g.shape = 2 if epoch+i == 2 else 1
                g.model_key = "synthetic-joint-opening"
                g.source_mask = 2
                g.plane_pose.position = Point(x=2.+2.*(epoch+i), y=0., z=1.)
                g.plane_pose.orientation.y = -math.sqrt(.5)
                g.plane_pose.orientation.w = math.sqrt(.5)
                g.crossing_target = Point(x=g.plane_pose.position.x, y=-.2, z=1.)
                g.nominal_budget.version = 1
                g.nominal_budget.body_width_m = g.nominal_budget.body_height_m = .4
                g.nominal_budget.safety_margin_m = .05
                g.nominal_region = [Point(x=g.plane_pose.position.x, y=y, z=z)
                                    for y,z in [(-.35,.7),(-.05,.7),(-.05,1.3),(-.35,1.3)]]
                g.center_error_m = .02
                g.normal_error_rad = g.in_plane_error_rad = -1.
                full = g.full_source
                full.version = 2
                if index % 12 == 0 or g.track_id not in cache:
                    cache[g.track_id] = history[-6]
                full.header.stamp = stamp(cache[g.track_id])
                full.header.frame_id = "global"
                full.shape = g.shape
                full.model_key = g.model_key
                full.plane_pose = copy.deepcopy(g.plane_pose)
                full.crossing_target = copy.deepcopy(g.plane_pose.position)
                full.nominal_budget = copy.deepcopy(g.nominal_budget)
                full.nominal_region = [Point(x=g.plane_pose.position.x, y=y, z=z)
                                      for y,z in [(-.6,.6),(.6,.6),(.6,1.4),(-.6,1.4)]]
                full.opening_region = [Point(x=g.plane_pose.position.x, y=y, z=z)
                                      for y,z in [(-.9,.3),(.9,.3),(.9,1.7),(-.9,1.7)]]
                full.quality = .9
                full.center_error_m = .01
                full.normal_error_rad = full.in_plane_error_rad = .001
                full.error_region_checked = full.error_region_nonempty = True
                if unknown_direction:
                    full.in_plane_error_rad=-1.
                if same_image:
                    full.version=1
                    full.header.stamp=stamp(source)
                    g.source_mask=3
                    g.complete_frame=True
                if historical_future and i > 0:
                    full.version = 1
                    g.source_mask = 1
                    g.complete_frame = True
                    g.observation_header = copy.deepcopy(full.header)
                    g.opening_region_version = 1
                    for field in ("plane_pose", "nominal_region", "opening_region", "nominal_budget",
                                  "center_error_m", "normal_error_rad", "in_plane_error_rad",
                                  "error_region_checked", "error_region_nonempty"):
                        setattr(g, field, copy.deepcopy(getattr(full, field)))
                if future_time:
                    g.observation_header = copy.deepcopy(m.header)
                    g.observation_header.stamp = stamp(source + 1.)
                m.planned_gates.append(g)
            send(UnifiedPassageShadow, "/planning/shadow/unified_passage_result", m, 10)
            prefixes.append(count)
        assert not state.startswith("abort"), (state, status)
        index += 1
        time.sleep(.012)
    internal = [e["speed"] for e in events if e.get("epoch") in (1,2)]
    result = dict(completed_gates=epoch, state=state, status=status, visible_prefixes=sorted(set(prefixes)),
                  internal_gate_speeds=internal, auto_arm_command_seen=400 in commands, events=events)
    assert 400 not in commands
    if negative:
        assert epoch == 0 and flight_start is None
        diagnostic="content_mismatch" if bad_hash else "joint_gate_observation_time_invalid" if future_time else "without_bounded_full_source"
        assert any(diagnostic in e.get("planner","") for e in events)
    else:
        assert epoch == 3, result
        assert sorted(set(prefixes)) == ([1,2] if late else [1,2,3])
        assert min(internal) > .2, result
        assert not any(e.get("state") in ("gate_search_hold", "gate_align") and e["t"] > flight_start+.05 for e in events)
finally:
    node.destroy_node()
    rclpy.shutdown()
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5.)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5.)
    log.close()
    (out/"result.json").write_text(json.dumps(result or dict(state=state, status=status, epoch=epoch, events=events), indent=2))
    (out/"setpoints.json").write_text(json.dumps(setpoints))
print(json.dumps({k:v for k,v in result.items() if k != "events"}))
