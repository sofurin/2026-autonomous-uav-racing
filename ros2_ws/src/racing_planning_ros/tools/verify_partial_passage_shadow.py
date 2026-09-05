"""Local ROS assessment -> world continuity regression, with synthetic VIO.

The recorded positive depth frame is repeated in a static synthetic scene.
This does not replay the actual flight motion or measure physical accuracy.
"""
import json
import array
import copy
import os
from pathlib import Path
import struct
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt32, String
from rosgraph_msgs.msg import Clock
from racing_interfaces.msg import PartialPassageAssessment as Assessment, PartialPassageShadow as Shadow
import yaml

assert os.environ.get('ROS_DOMAIN_ID') == '182'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
perception_binary, shadow_binary, raw_path, output_path = sys.argv[1:]
out = Path(output_path)
out.mkdir(parents=True, exist_ok=True)
raw = Path(raw_path).read_bytes()
base = '/partial_shadow_probe/'
common = dict(use_sim_time=True, assessment_topic=base+'assessment',
              target_epoch_topic=base+'epoch', mission_state_topic=base+'state')
perception_params = dict(common, assessment_enabled=True, depth_topic=base+'depth',
    camera_info_topic=base+'info', expected_shape_topic=base+'shape',
    model_profile='assumed-20260905-offline-only', assumed_outer_width_m=1.6,
    assumed_outer_heights_m=[0.9, 1.0, 1.1], assumed_opening_width_m=1.2,
    assumed_opening_height_m=0.7, assumed_plane_body_width_m=0.4,
    assumed_plane_body_height_m=0.4, assumed_pose_error_m=0.02,
    assumed_tracking_error_m=0.02, assumed_safety_margin_m=0.05, validity_timeout_s=0.5)
shadow_params = dict(common, shadow_enabled=True, shadow_topic=base+'shadow',
                     odometry_topic=base+'odom')
shadow_params.update({'openvins.'+k: v for k, v in {
    'calibration_id': 'synthetic-static-fixture-not-flight-calibration',
    'camera_to_imu_offset_s': 0.0, 'maximum_bracket_gap_s': 0.25,
    'transform_translation_uncertainty_m': 0.03,
    'transform_rotation_uncertainty_rad': 0.02,
    'imu_from_camera_depth_optical.translation.x': 0.0,
    'imu_from_camera_depth_optical.translation.y': 0.0,
    'imu_from_camera_depth_optical.translation.z': 0.0,
    'imu_from_camera_depth_optical.rotation.x': 0.0,
    'imu_from_camera_depth_optical.rotation.y': 0.0,
    'imu_from_camera_depth_optical.rotation.z': 0.0,
    'imu_from_camera_depth_optical.rotation.w': 1.0}.items()})

processes, logs = [], []
def start(name, binary, params):
    path = out/(name+'.yaml')
    path.write_text(yaml.safe_dump({name: {'ros__parameters': params}}))
    log = (out/(name+'.log')).open('w')
    process = subprocess.Popen([binary, '--ros-args', '--params-file', str(path)],
                               stdout=log, stderr=subprocess.STDOUT)
    logs.append(log)
    processes.append(process)
    return process

def stop(process):
    process.terminate()
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()

rclpy.init()
node = Node('partial_shadow_verification')
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
clock = node.create_publisher(Clock, '/clock', qos)
depth = node.create_publisher(Image, base+'depth', qos)
info = node.create_publisher(CameraInfo, base+'info', qos)
epoch_pub = node.create_publisher(UInt32, base+'epoch', qos)
state_pub = node.create_publisher(String, base+'state', qos)
odom_pub = node.create_publisher(Odometry, base+'odom', qos)
assess_pub = node.create_publisher(Assessment, base+'assessment',
    QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
               durability=DurabilityPolicy.TRANSIENT_LOCAL))
results, assessments = [], []
subs = [node.create_subscription(Shadow, base+'shadow', results.append,
    QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
               durability=DurabilityPolicy.TRANSIENT_LOCAL)),
    node.create_subscription(Assessment, base+'assessment', assessments.append,
    QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
               durability=DurabilityPolicy.TRANSIENT_LOCAL))]
ns = 100_000_000_000

def wait(predicate, timeout=5):
    end = time.monotonic()+timeout
    while time.monotonic() < end:
        if predicate():
            return
        for p in processes:
            if p.poll() is not None:
                raise RuntimeError('Unexpected process exit; inspect logs')
        rclpy.spin_once(node, timeout_sec=.005)
    raise TimeoutError(repr([(r.source_frame_index, r.status, r.consecutive_samples) for r in results[-6:]]))

def settle(duration=.03):
    end = time.monotonic()+duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.003)

def tick():
    global ns
    ns += 100_000_000
    message = Clock()
    message.clock.sec, message.clock.nanosec = divmod(ns, 10**9)
    clock.publish(message)
    settle()

def odometry():
    message = Odometry()
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(ns, 10**9)
    message.header.frame_id = 'global'
    message.child_frame_id = 'imu'
    message.pose.pose.orientation.w = 1.0
    odom_pub.publish(message)
    settle()

def verify(message):
    assert message.assessment_only and not message.path_clearance_checked
    if message.status == Shadow.STATUS_CONSISTENT:
        assert message.consecutive_samples >= 3 and len(message.feasible_polygon) >= 3
        assert message.header.frame_id == 'global'
        assert message.header.stamp.sec*10**9 + message.header.stamp.nanosec == ns
    else:
        assert not message.feasible_polygon
        assert message.target_point.x == message.target_point.y == message.target_point.z == 0.0
        q = message.plane_pose.orientation
        assert q.x == q.y == q.z == q.w == 0.0

def send_depth(expected, with_odom=True, empty=False):
    tick()
    if with_odom:
        odometry()
    h, w = struct.unpack('<ii', raw[:8])
    image = Image()
    image.header.stamp.sec, image.header.stamp.nanosec = divmod(ns, 10**9)
    image.header.frame_id = 'camera_depth_optical_frame'
    image.width, image.height, image.step = w, h, 2*w
    image.encoding = '16UC1'
    image.data = array.array('B', bytes(2*w*h) if empty else raw[8:])
    start_index = len(results)
    depth.publish(image)
    wait(lambda: any(m.status == expected for m in results[start_index:]))
    result = next(m for m in reversed(results[start_index:]) if m.status == expected)
    verify(result)
    return result

def change_epoch(value):
    tick()
    start_index = len(results)
    epoch_pub.publish(UInt32(data=value))
    wait(lambda: any(m.status == Shadow.STATUS_RESET for m in results[start_index:]))
    settle()

try:
    perception = start('partial_passage_assessment', perception_binary, perception_params)
    shadow = start('partial_passage_shadow', shadow_binary, shadow_params)
    wait(lambda: node.count_subscribers(base+'epoch') == 2 and
         node.count_subscribers(base+'depth') == 1 and results, 15)
    settle(.2)
    tick()
    camera = CameraInfo()
    camera.width, camera.height = 848, 480
    camera.header.frame_id = 'camera_depth_optical_frame'
    camera.k = [425.87762451171875, 0., 424.7430114746094, 0., 425.87762451171875, 248.15628051757812, 0., 0., 1.]
    info.publish(camera)
    change_epoch(7)
    assert send_depth(Shadow.STATUS_WAITING).consecutive_samples == 1
    assert send_depth(Shadow.STATUS_WAITING).consecutive_samples == 2
    result = send_depth(Shadow.STATUS_CONSISTENT)
    current = assessments[-1]
    assert current.status == Assessment.STATUS_CONDITIONAL_REGION
    # Identity extrinsics and zero camera position in this static fixture.
    for axis in ('x', 'y', 'z'):
        assert abs(getattr(result.target_point, axis)-getattr(current.target_point, axis)) < 1e-9
    # A confirmed target survives one bounded absence privately. Neither the
    # current consumer nor a late subscriber may see its old geometry.
    missing = send_depth(Shadow.STATUS_REJECTED, with_odom=False, empty=True)
    assert missing.consecutive_samples == 0
    assert assessments[-1].status == Assessment.STATUS_NO_REGION
    late = []
    late_sub = node.create_subscription(Shadow, base+'shadow', late.append,
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL))
    wait(lambda: late)
    verify(late[-1])
    assert late[-1].status == Shadow.STATUS_REJECTED
    node.destroy_subscription(late_sub)
    resumed = send_depth(Shadow.STATUS_CONSISTENT)
    assert resumed.source_frame_index > missing.source_frame_index
    # Multiple absences do not renew the last valid observation's deadline.
    for _ in range(4):
        assert send_depth(Shadow.STATUS_REJECTED, with_odom=False, empty=True).consecutive_samples == 0
    assert send_depth(Shadow.STATUS_WAITING).consecutive_samples == 1
    # A still-unconfirmed track cannot accumulate across even one absence.
    send_depth(Shadow.STATUS_REJECTED, with_odom=False, empty=True)
    assert send_depth(Shadow.STATUS_WAITING).consecutive_samples == 1
    assert send_depth(Shadow.STATUS_WAITING).consecutive_samples == 2
    send_depth(Shadow.STATUS_CONSISTENT)
    start_index = len(results)
    wait(lambda: any(m.status == Shadow.STATUS_STALE for m in results[start_index:]))
    verify(results[-1])
    send_depth(Shadow.STATUS_WAITING)
    send_depth(Shadow.STATUS_WAITING)
    send_depth(Shadow.STATUS_CONSISTENT)
    change_epoch(8)
    send_depth(Shadow.STATUS_WAITING)
    send_depth(Shadow.STATUS_AWAITING_ODOMETRY, with_odom=False)
    odometry()
    wait(lambda: results[-1].status == Shadow.STATUS_WAITING and results[-1].consecutive_samples == 2)
    send_depth(Shadow.STATUS_CONSISTENT)
    # Synthetic source mutation probes begin after stopping the image producer.
    current = assessments[-1]
    stop(perception)
    processes.remove(perception)
    # Two opposite choices for both in-plane axes describe the same aperture.
    # Exercise the ROS boundary without modifying any measured point.
    original_orientation = copy.deepcopy(current.plane_pose.orientation)
    original_world_target = copy.deepcopy(results[-1].target_point)
    for reverse_axes in (True, False):
        tick()
        odometry()
        current.header.stamp.sec, current.header.stamp.nanosec = divmod(ns, 10**9)
        current.source_frame_index += 1
        q = current.plane_pose.orientation
        o = original_orientation
        q.x, q.y, q.z, q.w = (o.y, -o.x, o.w, -o.z) if reverse_axes else (o.x, o.y, o.z, o.w)
        start_index = len(results)
        assess_pub.publish(current)
        wait(lambda: any(m.status == Shadow.STATUS_CONSISTENT for m in results[start_index:]))
        verify(results[-1])
        for axis in ('x', 'y', 'z'):
            assert abs(getattr(results[-1].target_point, axis)-getattr(original_world_target, axis)) < 1e-9
    tick()
    odometry()
    current.header.stamp.sec, current.header.stamp.nanosec = divmod(ns, 10**9)
    current.source_frame_index += 1
    current.model_profile = 'changed-assumptions'
    start_index = len(results)
    assess_pub.publish(current)
    wait(lambda: any(m.status == Shadow.STATUS_IDENTITY_CHANGED for m in results[start_index:]))
    # With the perception process gone and ROS time frozen, only this consumer's
    # steady pending deadline can end the wait for missing odometry.
    tick()
    current.header.stamp.sec, current.header.stamp.nanosec = divmod(ns, 10**9)
    current.source_frame_index += 1
    start_index = len(results)
    assess_pub.publish(current)
    wait(lambda: any(m.status == Shadow.STATUS_AWAITING_ODOMETRY for m in results[start_index:]))
    wait(lambda: results[-1].status == Shadow.STATUS_STALE)
    verify(results[-1])
    verify(results[-1])
    current.model_profile = perception_params['model_profile']
    tick()
    odometry()
    current.header.stamp.sec, current.header.stamp.nanosec = divmod(ns, 10**9)
    current.source_frame_index += 1
    start_index = len(results)
    assess_pub.publish(current)
    wait(lambda: any(m.status == Shadow.STATUS_IDENTITY_CHANGED for m in results[start_index:]))
    assert node.count_publishers('/fmu/in/trajectory_setpoint') == 0
    assert node.count_publishers('/planning/shadow/selection') == 0
    report = dict(recorded_depth_static_synthetic_vio=True, three_frame_continuity=True,
        transformed_target_matches=True, steady_expiry=True, epoch_reset=True,
        waits_for_exact_odometry=True, profile_change_latches=True,
        missing_odometry_steady_deadline=True,
        confirmed_short_dropout_recovers_on_new_geometry=True,
        no_region_requires_no_odometry=True, no_region_late_subscriber_cleared=True,
        repeated_absence_cannot_renew_support=True, unconfirmed_absence_restarts_count=True,
        opposite_in_plane_axes_preserve_current_world_target=True,
        no_flight_or_existing_selection_output=True, path_clearance_checked=False)
    (out/'summary.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2), flush=True)
finally:
    for process in processes:
        stop(process)
    for log in logs:
        log.close()
    node.destroy_node()
    rclpy.shutdown()
