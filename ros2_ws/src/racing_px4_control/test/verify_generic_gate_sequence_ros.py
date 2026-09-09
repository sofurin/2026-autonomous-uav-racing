"""Local ROS first-gate background planning check; synthetic perception.

This exercises the real node interface, not PX4 dynamics or camera perception.
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from builtin_interfaces.msg import Time
from racing_interfaces.msg import UnifiedPassageShadow, UnifiedPassageTrack, GateDetectionArray, GateDetection
from px4_msgs.msg import (
    EstimatorStatusFlags, TrajectorySetpoint, VehicleCommand,
    VehicleLandDetected, VehicleLocalPosition, VehicleStatus,
)
from std_msgs.msg import Bool, Float64, String, UInt32

assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
assert os.environ.get("ROS_DOMAIN_ID") == "199"
root = Path(os.environ.get("RACING_CAPTURE_TEST_OUTPUT", "/tmp/generic-gate-sequence-ros"))
root.mkdir(parents=True, exist_ok=True)
params = dict(
    allow_mission_start=True, auto_start=True, allow_arming_command=False,
    enable_gate_alignment=True, gate_search_hold_mode=True, smooth_first_gate_capture=False, planner_first_gate_handoff=True,
    planner_controller_aligned_trial=True, planner_continuous_handoff=True,
    planner_max_speed_m_s=1., planner_max_acceleration_m_s2=1.5,
    planner_tracking_allowance_m=.16,
    planner_camera_translation_imu=[0., 0., 0.], planner_camera_rotation_imu_xyzw=[0., 0., 0., 1.],
    planner_camera_to_imu_offset_s=0.,
    enable_planner_three_gate=False, enable_planner_gate_sequence=True, enable_gate_crossing=True,
    planner_remembered_handoff=True, planner_cross_track_feedback=True,
    planner_stopping_clearance_m=.8, gate_cross_clearance_m=.8, max_horizontal_distance_m=20.,
    planner_tracking_full_speed_fraction=.6, planner_tracking_hold_fraction=.9,
    takeoff_altitude_m=1.5, max_altitude_m=1.9, preflight_stable_s=0., warmup_duration_s=0.,
    gate_acquire_hold_s=.4, gate_acquire_evidence_window_s=.6, gate_acquire_min_observations=4,
    gate_acquire_dropout_grace_s=.15, phase_timeout_s=20., task_sequence="circle,rectangle,circle,rectangle,circle,rectangle",
    gate_count=6, max_alignment_vertical_step_m=.60,
)
cmd = [os.environ.get("RACING_OFFBOARD_BINARY",
                      "/tmp/three-gate-build/racing_px4_control/offboard_mission"), "--ros-args", "--log-level", "offboard_mission:=debug"]
for key, value in params.items():
    cmd += ["-p", f"{key}:={str(value).lower() if isinstance(value, bool) else value}"]
for topic in ("trajectory_setpoint", "vehicle_command", "offboard_control_mode"):
    cmd += ["-r", f"/fmu/in/{topic}:=/capture_test/{topic}"]

log = (root / "node.log").open("w")
process = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init()
node = rclpy.create_node("generic_gate_sequence_reference_follower")
sensor = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
publishers = {}
state = ""
position = [0., 0., 0.]
velocity = [0., 0., 0.]
samples = []
events = []
commands = []
statuses = []
armed = offboard = False
first_view = None
takeoff_time = None
last_setpoint_time = None
last_guidance_time = 0.
completed = 0
fault = os.environ.get("RACING_SEQUENCE_FAULT", "")
assert fault in ("", "missing_circle")
no_observation = False
history = []
last_preview_time = 0.
preview_frames = []
shapes = ["circle", "rectangle", "circle", "rectangle", "circle", "rectangle"]
def goal_for(index):
    return [1.5+2.*index, .15*(index%2), -1.-.2*(index%3)]


def send(cls, topic, message, qos=sensor):
    if topic not in publishers:
        publishers[topic] = node.create_publisher(cls, topic, qos)
    publishers[topic].publish(message)


def on_state(message):
    global state, takeoff_time
    if state != message.data:
        state = message.data
        events.append([time.monotonic(), state])
        if state == "takeoff":
            takeoff_time = time.monotonic()


def on_setpoint(message):
    global position, velocity, last_setpoint_time
    now = time.monotonic()
    dt = min(.05, max(0., now - last_setpoint_time)) if last_setpoint_time else 0.
    last_setpoint_time = now
    target = [float(v) for v in message.position]
    feedforward = all(math.isfinite(v) for v in message.velocity)
    if feedforward:
        position = target
        velocity = [float(v) for v in message.velocity]
    elif dt > 0.:
        # A position-only takeoff command cannot teleport the aircraft to 1.5 m.
        velocity = [max(-.3, min(.3, (target[i] - position[i]) / dt)) for i in range(3)]
        position = [position[i] + velocity[i] * dt for i in range(3)]
    samples.append(dict(t=now, p=target, measured=position[:], v=[float(v) for v in message.velocity],
                        a=[float(v) for v in message.acceleration], state=state,
                        feedforward=feedforward))


def on_completed(message):
    global completed
    completed = message.data


node.create_subscription(UInt32, "/offboard_mission/completed_gate_count", on_completed, latched)
node.create_subscription(String, "/offboard_mission/state", on_state, latched)
node.create_subscription(String, "/offboard_mission/planner_status", lambda m: statuses.append(m.data), latched)
node.create_subscription(TrajectorySetpoint, "/capture_test/trajectory_setpoint", on_setpoint, 10)
node.create_subscription(VehicleCommand, "/capture_test/vehicle_command",
                         lambda m: commands.append(int(m.command)), 10)
try:
    deadline = time.monotonic() + 60.
    while time.monotonic() < deadline:
        assert process.poll() is None, "controller exited"
        for _ in range(12):
            rclpy.spin_once(node, timeout_sec=0.)
        if state == "wait_for_arm":
            armed = True
        if state == "wait_for_offboard":
            offboard = True
        now = time.time()
        history.append((now, position[:]))
        goal = goal_for(min(completed,5))
        send(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1",
             VehicleLocalPosition(timestamp=int(now * 1e6), timestamp_sample=int(now * 1e6),
                                  x=float(position[0]), y=float(position[1]), z=float(position[2]),
                                  vx=float(velocity[0]), vy=float(velocity[1]), vz=float(velocity[2]),
                                  heading=0., xy_valid=True, z_valid=True, v_xy_valid=True,
                                  v_z_valid=True, heading_good_for_control=True))
        send(VehicleStatus, "/fmu/out/vehicle_status_v1",
             VehicleStatus(pre_flight_checks_pass=True, arming_state=2 if armed else 1,
                           nav_state=14 if offboard else 2))
        send(VehicleLandDetected, "/fmu/out/vehicle_land_detected", VehicleLandDetected(landed=not armed or position[2] > -.015))
        send(EstimatorStatusFlags, "/fmu/out/estimator_status_flags",
             EstimatorStatusFlags(cs_ev_pos=True, cs_ev_hgt=True))
        send(Bool, "/uav/vio_sanity_ok", Bool(data=True), latched)
        send(Float64, "/uav/vio_prediction_error_ratio", Float64(data=0.))
        odom = Odometry()
        odom.header.stamp = node.get_clock().now().to_msg()
        odom.pose.pose.position.x = float(position[1])
        odom.pose.pose.position.y = float(position[2])
        odom.pose.pose.position.z = float(position[0])
        odom.pose.pose.orientation.w = 1.
        send(Odometry, "/ov_msckf/odomimu", odom)
        visible = position[2] <= -.45 and completed == 0
        if visible and first_view is None:
            first_view = time.monotonic()
        send(String, "/perception/square_gate/shape", String(data=shapes[min(completed,5)]), 10)
        send(Bool, "/perception/square_gate/guidance_valid", Bool(data=visible), 10)
        send(Bool, "/perception/square_gate/centered", Bool(data=abs(position[2] + 1.) < .1), 10)
        if visible and time.monotonic() - last_guidance_time >= 1. / 30.:
            last_guidance_time = time.monotonic()
            guide = Vector3Stamped()
            guide.header.stamp = node.get_clock().now().to_msg()
            guide.vector.x = goal[1] - position[1]
            center_z = goal[2]
            guide.vector.y = center_z - position[2]
            guide.vector.z = goal[0] - position[0]
            send(Vector3Stamped, "/perception/square_gate/guidance_error", guide, 10)
            shadow = UnifiedPassageShadow()
            stamp = node.get_clock().now().nanoseconds - 40000000
            shadow.header.stamp = Time(sec=stamp // 1000000000, nanosec=stamp % 1000000000)
            shadow.header.frame_id = "global"
            shadow.status = shadow.STATUS_CANDIDATE_BUILT
            shadow.target_id = 1
            shadow.target_epoch = 0
            shadow.shadow_only = shadow.candidate_only = True
            gate = UnifiedPassageTrack(track_id=1, complete_frame=True, shape=2 if shapes[completed] == "circle" else 1)
            gate.crossing_target.y = -1.
            gate.crossing_target.z = 1.5
            gate.plane_pose.orientation.x = 1.
            gate.plane_pose.orientation.w = 0.
            shadow.planned_gates = [gate]
            send(UnifiedPassageShadow, "/planning/shadow/unified_passage_result", shadow, 10)
        if time.monotonic()-last_preview_time >= 1./30. and state in ("gate_cross", "post_gate_acquire"):
            next_index = completed + (1 if state == "gate_cross" else 0)
            if 0 < next_index < len(shapes):
                old = next((h for h in reversed(history) if now-h[0] >= .04), None)
                if old:
                    stamp_s, source_position = old
                    target = goal_for(next_index)
                    batch = GateDetectionArray()
                    batch.header.frame_id = "camera_depth_optical_frame"
                    batch.header.stamp = Time(sec=int(stamp_s), nanosec=int((stamp_s-int(stamp_s))*1e9))
                    batch.is_full_frame = True
                    batch.evaluated_shape_mask = 2 if shapes[next_index] == "circle" else 1
                    detection = GateDetection()
                    detection.shape = batch.evaluated_shape_mask
                    detection.geometry_confidence = .8
                    detection.pose.position.x = target[1]-source_position[1]
                    detection.pose.position.y = target[2]-source_position[2]
                    detection.pose.position.z = target[0]-source_position[0]
                    detection.pose.orientation.x = 1.
                    detection.pose.orientation.w = 0.
                    batch.detections = [detection]
                    if fault == "missing_circle" and next_index == 2:
                        batch.evaluated_shape_mask = 1  # Rectangle-only pass cannot attest a circle.
                    send(GateDetectionArray, "/perception/gates/detections", batch)
                    preview_frames.append([next_index, stamp_s, state])
                    last_preview_time = time.monotonic()
        if (fault and state == "gate_search_hold" and completed == 2) or completed >= len(shapes) or state in ("abort_landing", "aborted") or (no_observation and state == "gate_search_hold"):
            break
        time.sleep(.01)

    assert 400 not in commands and 21 not in commands, commands
    if fault:
        assert completed == 2 and state == "gate_search_hold", (state, events, statuses)
        assert "remembered_handoff_executing_gate_3" not in statuses, statuses
        assert abs(position[0] - 4.3) < .03, position
        assert math.dist(velocity, [0., 0., 0.]) < .01, velocity
        result = dict(passed=True, fault=fault, completed_gates=completed, state=state,
                      final_position=position[:])
    else:
        assert completed == len(shapes), (state, events, sorted(set(statuses)))
        assert "first_gate_planned_crossing_executing" in statuses, sorted(set(statuses))
        for index in range(1,len(shapes)):
            assert f"remembered_handoff_executing_gate_{index+1}" in statuses, sorted(set(statuses))
            assert any(f[0]==index and f[2]=="gate_cross" for f in preview_frames), index
        assert not any(e[1] in ("gate_align", "gate_approach", "gate_search_hold") for e in events), events
        moving = [s for s in samples if s["feedforward"]]
        assert len(moving) >= 10
        assert moving[0]["p"][2] > -1.3 and moving[0]["v"][2] < -.05, moving[0]
        assert all(math.isfinite(x) for s in moving for x in s["v"] + s["a"])
        result = dict(passed=True, completed_gates=completed, entry_height_m=-moving[0]["p"][2],
                      entry_upward_velocity_m_s=-moving[0]["v"][2],
                      visibility_to_entry_s=moving[0]["t"]-first_view,
                      takeoff_to_entry_s=moving[0]["t"]-takeoff_time,
                      sequence_elapsed_s=events[-1][0]-takeoff_time, shapes=shapes)
    result.update(statuses=sorted(set(statuses)), commands=commands,
                  evidence="localhost real ROS node and worker; synthetic perception and bounded ideal follower; not a flight prediction")
    (root / "result.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result))
finally:
    node.destroy_node()
    rclpy.shutdown()
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
    log.close()
    (root / "samples.json").write_text(json.dumps(samples))
    (root / "events.json").write_text(json.dumps(events))
