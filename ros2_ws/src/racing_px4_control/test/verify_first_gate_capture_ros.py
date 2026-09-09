"""Local ROS interface check; ideal follower, not a camera/aircraft simulation."""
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
from px4_msgs.msg import (
    EstimatorStatusFlags, TrajectorySetpoint, VehicleCommand,
    VehicleLandDetected, VehicleLocalPosition, VehicleStatus,
)
from std_msgs.msg import Bool, Float64, String

assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
assert os.environ.get("ROS_DOMAIN_ID") == "199"
dropout = "--dropout" in sys.argv
lag = "--lag" in sys.argv
outlier = "--outlier" in sys.argv
root = Path(os.environ.get("RACING_CAPTURE_TEST_OUTPUT", "/tmp/first-gate-capture-ros"))
root.mkdir(parents=True, exist_ok=True)
params = dict(
    allow_mission_start=True, auto_start=True, allow_arming_command=False,
    enable_gate_alignment=True, gate_search_hold_mode=True, smooth_first_gate_capture=True,
    takeoff_altitude_m=1.5, max_altitude_m=1.9, preflight_stable_s=0., warmup_duration_s=0.,
    gate_acquire_hold_s=.4, gate_acquire_evidence_window_s=.6, gate_acquire_min_observations=4,
    gate_acquire_dropout_grace_s=.15, phase_timeout_s=20., task_sequence="rectangle",
)
cmd = [os.environ.get("RACING_OFFBOARD_BINARY",
                      "/tmp/three-gate-build/racing_px4_control/offboard_mission"), "--ros-args"]
for key, value in params.items():
    cmd += ["-p", f"{key}:={str(value).lower() if isinstance(value, bool) else value}"]
for topic in ("trajectory_setpoint", "vehicle_command", "offboard_control_mode"):
    cmd += ["-r", f"/fmu/in/{topic}:=/capture_test/{topic}"]

log = (root / "node.log").open("w")
process = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init()
node = rclpy.create_node("first_gate_capture_reference_follower")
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
    global position, velocity
    target = [float(v) for v in message.position]
    stalled = lag and first_view is not None and .45 < time.monotonic() - first_view < 1.45
    if not stalled:
        position = target
    velocity = ([0., 0., 0.] if stalled else
                [float(v) if math.isfinite(v) else 0. for v in message.velocity])
    samples.append(dict(t=time.monotonic(), p=target, measured=position[:], v=[float(v) for v in message.velocity],
                        a=[float(v) for v in message.acceleration], state=state))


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
        send(VehicleLandDetected, "/fmu/out/vehicle_land_detected", VehicleLandDetected(landed=not armed))
        send(EstimatorStatusFlags, "/fmu/out/estimator_status_flags",
             EstimatorStatusFlags(cs_ev_pos=True, cs_ev_hgt=True))
        send(Bool, "/uav/vio_sanity_ok", Bool(data=True), latched)
        send(Float64, "/uav/vio_prediction_error_ratio", Float64(data=0.))
        visible = position[2] <= -.90
        if visible and first_view is None:
            first_view = time.monotonic()
        if dropout and first_view is not None and time.monotonic() - first_view > .35:
            visible = False
        send(String, "/perception/square_gate/shape", String(data="rectangle"), 10)
        send(Bool, "/perception/square_gate/guidance_valid", Bool(data=visible), 10)
        send(Bool, "/perception/square_gate/centered", Bool(data=abs(position[2] + 1.21) < .1), 10)
        if visible:
            guide = Vector3Stamped()
            guide.header.stamp = node.get_clock().now().to_msg()
            guide.vector.x = 0.
            center_z = -1.0 if outlier and time.monotonic() - first_view < .08 else -1.21
            guide.vector.y = center_z - position[2]
            guide.vector.z = 2.
            send(Vector3Stamped, "/perception/square_gate/guidance_error", guide, 10)
        if state in ("gate_align", "gate_search_hold", "abort_landing", "aborted"):
            break
        time.sleep(.01)

    expected = "gate_search_hold" if dropout else "gate_align"
    assert state == expected, (state, events)
    assert first_view is not None and takeoff_time is not None
    moving = [s for s in samples if s["t"] >= first_view and s["state"] == "takeoff"]
    assert len(moving) >= 10
    assert all(math.isfinite(x) for s in moving for x in s["v"] + s["a"])
    assert min(s["v"][2] for s in moving[:5]) < -.05
    max_step = max(abs(b["p"][2] - a["p"][2]) for a, b in zip(moving, moving[1:]))
    assert max_step < .04, max_step
    assert min(s["p"][2] for s in moving) >= -1.24
    assert abs(position[2] + 1.21) < .03, position
    assert all(abs(s["v"][2]) <= 1.001 and abs(s["a"][2]) <= 1.501 for s in moving)
    assert 400 not in commands and 21 not in commands, commands
    if lag:
        assert "first_gate_tracking_braking" in statuses, statuses
        assert "first_gate_tracking_resumed" in statuses, statuses
    result = dict(passed=True, dropout=dropout, lag=lag, outlier=outlier, state=state,
                  peak_tracking_error_m=max(abs(s["p"][2] - s["measured"][2]) for s in moving),
                  statuses=sorted(set(statuses)),
                  capture_to_state_s=events[-1][0] - first_view,
                  takeoff_to_state_s=events[-1][0] - takeoff_time,
                  max_target_step_m=max_step, final_height_m=-position[2], commands=commands,
                  evidence="localhost ROS node with ideal reference follower; not a flight prediction")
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
