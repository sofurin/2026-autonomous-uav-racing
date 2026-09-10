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
from racing_interfaces.msg import UnifiedPassageShadow, UnifiedPassageTrack
from px4_msgs.msg import (
    EstimatorStatusFlags, TrajectorySetpoint, VehicleCommand,
    VehicleLandDetected, VehicleLocalPosition, VehicleStatus,
)
from std_msgs.msg import Bool, Float64, String, UInt32

assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
assert os.environ.get("ROS_DOMAIN_ID") == "199"
root = Path(os.environ.get("RACING_CAPTURE_TEST_OUTPUT", "/tmp/first-gate-handoff-ros"))
root.mkdir(parents=True, exist_ok=True)
params = dict(
    allow_mission_start=True, auto_start=True, allow_arming_command=False,
    enable_gate_alignment=True, gate_search_hold_mode=True, smooth_first_gate_capture=False, planner_first_gate_handoff=True,
    planner_first_gate_approach=("--single-approach" in sys.argv or "--confirm-approach" in sys.argv),
    planner_controller_aligned_trial=True, planner_continuous_handoff=True,
    planner_max_speed_m_s=1., planner_max_acceleration_m_s2=1.5,
    planner_tracking_allowance_m=.16,
    planner_camera_translation_imu=[0., 0., 0.], planner_camera_rotation_imu_xyzw=[0., 0., 0., 1.],
    planner_camera_to_imu_offset_s=0.,
    enable_planner_three_gate=True, enable_gate_crossing=True,
    takeoff_altitude_m=1.5, max_altitude_m=1.9, preflight_stable_s=0., warmup_duration_s=0.,
    gate_acquire_hold_s=.4, gate_acquire_evidence_window_s=.6, gate_acquire_min_observations=4,
    gate_acquire_dropout_grace_s=.15, phase_timeout_s=20., task_sequence="rectangle,rectangle,circle",
    gate_count=3, max_alignment_vertical_step_m=.60,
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
node = rclpy.create_node("first_gate_handoff_reference_follower")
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
no_observation = "--no-observation" in sys.argv
single_approach = "--single-approach" in sys.argv
wrong_shape = "--wrong-shape" in sys.argv
confirm_approach = "--confirm-approach" in sys.argv
sent_views = 0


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
        # Synthetic fast takeoff: peak 1.01, easing to the recorded request's
        # .57 m/s near gate visibility. This is not a replay of PX4 dynamics.
        climb_limit = (1.01 if -position[2] < .65 else .57) if "--fast-climb" in sys.argv else .3
        velocity = [max(-climb_limit, min(climb_limit, (target[i] - position[i]) / dt)) for i in range(3)]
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
    deadline = time.monotonic() + 20.
    while time.monotonic() < deadline:
        assert process.poll() is None, "controller exited"
        for _ in range(12):
            rclpy.spin_once(node, timeout_sec=0.)
        if state == "wait_for_arm":
            armed = True
        if state == "wait_for_offboard":
            offboard = True
        now = time.time()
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
        visible = position[2] <= -.45 and not no_observation
        if single_approach or confirm_approach:
            visible = visible and (sent_views == 0 or
                (confirm_approach and first_view is not None and time.monotonic()-first_view > .35))
        if visible and first_view is None:
            first_view = time.monotonic()
        send(String, "/perception/square_gate/shape", String(data="rectangle"), 10)
        send(Bool, "/perception/square_gate/guidance_valid", Bool(data=visible), 10)
        send(Bool, "/perception/square_gate/centered", Bool(data=abs(position[2] + 1.) < .1), 10)
        if visible and time.monotonic() - last_guidance_time >= 1. / 30.:
            last_guidance_time = time.monotonic()
            sent_views += 1
            guide = Vector3Stamped()
            guide.header.stamp = node.get_clock().now().to_msg()
            guide.vector.x = -position[1]
            center_z = -1.
            guide.vector.y = center_z - position[2]
            guide.vector.z = 1.5 - position[0]
            send(Vector3Stamped, "/perception/square_gate/guidance_error", guide, 10)
            shadow = UnifiedPassageShadow()
            stamp = node.get_clock().now().nanoseconds - 40000000
            shadow.header.stamp = Time(sec=stamp // 1000000000, nanosec=stamp % 1000000000)
            shadow.header.frame_id = "global"
            shadow.status = shadow.STATUS_CANDIDATE_BUILT
            shadow.target_id = 1
            shadow.target_epoch = 0
            shadow.shadow_only = shadow.candidate_only = True
            gate = UnifiedPassageTrack(track_id=1, complete_frame=True, shape=2 if wrong_shape else 1)
            gate.crossing_target.y = -1.
            gate.crossing_target.z = 1.5
            gate.plane_pose.orientation.x = 1.
            gate.plane_pose.orientation.w = 0.
            shadow.planned_gates = [gate]
            send(UnifiedPassageShadow, "/planning/shadow/unified_passage_result", shadow, 10)
        if completed >= 1 or state in ("abort_landing", "aborted") or ((no_observation or single_approach) and state == "gate_search_hold"):
            break
        time.sleep(.01)

    assert 400 not in commands and 21 not in commands, commands
    if wrong_shape:
        assert sent_views == 1 and completed == 0 and state == "gate_search_hold", (state, events)
        assert all(not s["feedforward"] for s in samples), sorted(set(statuses))
        result = dict(passed=True, wrong_shape=True, completed_gates=0)
    elif single_approach:
        assert sent_views == 1 and completed == 0 and state == "gate_search_hold", (sent_views, state, events, sorted(set(statuses)))
        assert any(e[1] == "first_gate_approach" for e in events), events
        moving = [s for s in samples if s["feedforward"]]
        assert len(moving) >= 10 and all(s["p"][0] <= .6 + 1e-5 for s in moving), moving[-1:]
        assert any(s["v"][0] > .05 and abs(s["v"][2]) > .05 for s in moving)
        assert abs(position[0]-.6) < .08 and abs(position[2]+1.) < .08, position
        result = dict(passed=True, single_approach=True, completed_gates=completed, stopping_position_m=position)
    elif no_observation:
        assert completed == 0 and state == "gate_search_hold", (state, events)
        assert all(not s["feedforward"] for s in samples), sorted(set(statuses))
        assert -position[2] >= 1.3, position
        result = dict(passed=True, no_observation=True, final_height_m=-position[2])
    else:
        assert completed == 1, (state, events, sorted(set(statuses)))
        assert "first_gate_planned_crossing_executing" in statuses, sorted(set(statuses))
        assert not any(e[1] in ("gate_align", "gate_approach") for e in events), events
        moving = [s for s in samples if s["feedforward"]]
        assert len(moving) >= 10
        assert moving[0]["p"][2] > -1.3 and moving[0]["v"][2] < -.05, moving[0]
        assert all(math.isfinite(x) for s in moving for x in s["v"] + s["a"])
        if confirm_approach:
            assert any(e[1] == "first_gate_approach" for e in events), events
            entry = next(s for s in moving if s["state"] == "gate_cross")
            assert entry["v"][0] > .05, entry
        result = dict(passed=True, completed_gates=completed, entry_height_m=-moving[0]["p"][2],
                      entry_upward_velocity_m_s=-moving[0]["v"][2],
                      visibility_to_entry_s=moving[0]["t"]-first_view,
                      takeoff_to_entry_s=moving[0]["t"]-takeoff_time,
                      first_gate_elapsed_s=events[-1][0]-takeoff_time)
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
    (root / "statuses.json").write_text(json.dumps(statuses))
