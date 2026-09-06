"""Real ROS node, synthetic gate/VIO events; verifies local preview lifecycle.

No physical gate dimensions, measured course layout, or clearance is asserted.
"""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import UInt32, String
from racing_interfaces.msg import (
    GateDetection, GateDetectionArray, PlannerPreviewScope,
    PlannerShadowSelection, RollingMincoShadowResult,
)
import yaml

assert os.environ.get('ROS_DOMAIN_ID') == '185'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
binary, output = sys.argv[1:]
out = Path(output)
out.mkdir(parents=True, exist_ok=True)
package = Path(__file__).resolve().parents[1]
config = yaml.safe_load((package / 'config/rolling_minco_shadow_nuc_819312070652.yaml').read_text())['rolling_minco_shadow']['ros__parameters']
config.update(use_sim_time=True, mission_epoch_preview_enabled=True,
              partial_passage_minco_enabled=False)
config['openvins.calibration_id'] = 'synthetic-mission-preview-test'
config['openvins.camera_to_imu_offset_s'] = 0.
# This exact synthetic fixture isolates lifecycle/prefix behavior. These small
# explicit test errors are NOT changes to hardware admission/calibration bounds.
config['openvins.transform_translation_uncertainty_m'] = .005
config['openvins.transform_rotation_uncertainty_rad'] = .005
config['adapter.rectangle.center_uncertainty_m'] = .02
for axis in 'xyz':
    config['openvins.imu_from_camera_depth_optical.translation.' + axis] = 0.
    config['openvins.imu_from_camera_depth_optical.rotation.' + axis] = 0.
config['openvins.imu_from_camera_depth_optical.rotation.w'] = 1.
path = out / 'config.yaml'
path.write_text(yaml.safe_dump({'rolling_minco_shadow': {'ros__parameters': config}}))
base = '/mission_preview_test/'
topics = {'/ov_msckf/odomimu': 'odom', '/perception/gates/detections': 'detections',
          '/offboard_mission/target_epoch': 'epoch', '/offboard_mission/state': 'state',
          '/planning/shadow/preview_scope': 'scope',
          '/planning/shadow/selection': 'selection',
          '/planning/shadow/rolling_minco_result': 'result'}
args = [binary, '--ros-args', '--params-file', str(path)]
for topic, suffix in topics.items():
    args += ['-r', topic + ':=' + base + suffix]
log = (out / 'node.log').open('w')
process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
rclpy.init()
node = rclpy.create_node('mission_preview_runtime_test')
q = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL)
dp = node.create_publisher(GateDetectionArray, base + 'detections', q)
op = node.create_publisher(Odometry, base + 'odom', q)
ep = node.create_publisher(UInt32, base + 'epoch', q)
sp = node.create_publisher(String, base + 'state', q)
cp = node.create_publisher(Clock, '/clock', q)
scopes, selections, results = [], [], []
subscriptions = [node.create_subscription(cls, base + suffix, dest.append, qos)
                 for cls, suffix, dest, qos in [
                     (PlannerPreviewScope, 'scope', scopes, latched),
                     (PlannerShadowSelection, 'selection', selections, q),
                     (RollingMincoShadowResult, 'result', results, q)]]


def spin(duration=.06):
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.005)


def wait(predicate, seconds=8):
    deadline = time.monotonic() + seconds
    while not predicate():
        assert process.poll() is None, 'node exited; see node.log'
        assert time.monotonic() < deadline, 'timeout; see node.log'
        spin(.02)


def clock(ns):
    c = Clock()
    c.clock.sec, c.clock.nanosec = divmod(ns, 10**9)
    cp.publish(c)
    spin(.03)


def odom(ns, x=0., yaw=0.):
    o = Odometry()
    o.header.stamp.sec, o.header.stamp.nanosec = divmod(ns, 10**9)
    o.header.frame_id, o.child_frame_id = 'global', 'imu'
    o.pose.pose.position.x, o.pose.pose.position.z = x, 1.
    o.pose.pose.orientation.z = math.sin(yaw/2)
    o.pose.pose.orientation.w = math.cos(yaw/2)
    op.publish(o)
    spin(.02)


def batch(ns, index, positions):
    b = GateDetectionArray()
    b.header.stamp.sec, b.header.stamp.nanosec = divmod(ns, 10**9)
    b.header.frame_id = 'camera_depth_optical_frame'
    b.source_frame_index = index
    b.source_image_width = b.roi.width = 640
    b.source_image_height = b.roi.height = 480
    b.is_full_frame, b.valid_depth_fraction, b.evaluated_shape_mask = True, .8, 3
    for x in positions:
        d = GateDetection()
        d.shape = GateDetection.SHAPE_RECTANGLE
        d.pose.position.x = x
        d.pose.orientation.y, d.pose.orientation.w = -math.sqrt(.5), math.sqrt(.5)
        d.measured_outer_width_m, d.measured_outer_height_m = 1.4, .9
        d.nominal_opening_width_m, d.nominal_opening_height_m = 1.2, .7
        d.plane_rms_m, d.detection_quality, d.geometry_confidence = .02, .9, .8
        b.detections.append(d)
    return b


def send(ns, index, positions, x=0., yaw=0.):
    clock(ns)
    odom(ns, x, yaw)
    before = len(results)
    dp.publish(batch(ns, index, positions))
    wait(lambda: len(results) > before)
    assert results[-1].source_frame_index == index
    assert results[-1].tracker_source_instance == scopes[-1].tracker_source_instance
    return results[-1]


try:
    wait(lambda: scopes and node.count_subscribers(base + 'detections') == 1)
    assert scopes[-1].status == PlannerPreviewScope.STATUS_WAITING_FOR_EPOCH
    clock(10_000_000_000)
    ep.publish(UInt32(data=0))
    wait(lambda: scopes[-1].status == PlannerPreviewScope.STATUS_ACTIVE)
    first_source = scopes[-1].tracker_source_instance
    # Incremental prefix must grow from one to two to three measured gates.
    prefix_counts = []
    for i in range(1, 10):
        positions = [2., 3.5, 5.][:1 + (i-1)//3]
        result = send(10_000_000_000 + i*100_000_000, i, positions)
        if i % 3 == 0:
            assert result.builder_status == result.BUILDER_STATUS_UNCERTIFIED_CANDIDATE_BUILT
            assert result.prefix_gate_count == i//3, (i, str(result), str(selections[-1]))
            prefix_counts.append(result.prefix_gate_count)
    count = len(scopes)
    ep.publish(UInt32(data=0))
    spin()
    assert len(scopes) == count, 'duplicate epoch reset the target'
    # Queue an image without its future VIO, then invalidate it at the boundary.
    clock(11_000_000_000)
    before = len(results)
    dp.publish(batch(11_000_000_000, 10, [2., 3.5, 5.]))
    spin()
    assert len(results) == before
    clock(12_000_000_000)
    ep.publish(UInt32(data=1))
    wait(lambda: scopes[-1].target_epoch == 1)
    assert scopes[-1].tracker_source_instance != first_source
    late = []
    late_sub = node.create_subscription(PlannerPreviewScope, base + 'scope', late.append, latched)
    wait(lambda: late)
    assert late[-1].target_epoch == 1
    odom(11_000_000_000)
    dp.publish(batch(11_000_000_000, 11, [2.]))
    spin()
    assert len(results) == before, 'old queued/source image survived reset'
    for i in (12, 13, 14):
        result = send(12_000_000_000+(i-11)*100_000_000, i, [1.], x=2.5)
        assert result.prefix_gate_count == (1 if i == 14 else 0)
    assert result.builder_status == 0
    second_source = result.tracker_source_instance
    assert second_source != first_source
    assert abs(result.terminal_stop_position_m.x - 4.) < 1e-9
    # Empty imagery at the epoch boundary must not permanently freeze the
    # heading before the vehicle turns to find its first local preview target.
    clock(12_500_000_000)
    ep.publish(UInt32(data=2))
    wait(lambda: scopes[-1].target_epoch == 2)
    result = send(12_600_000_000, 15, [], x=2.5)
    assert result.prefix_gate_count == 0
    for i in (16, 17, 18):
        result = send(12_700_000_000+(i-16)*100_000_000, i, [1.], x=2.5, yaw=math.pi/2)
    assert result.prefix_gate_count == 1, 'search turn still uses empty-frame heading'
    assert result.builder_status == 0
    assert abs(result.terminal_stop_position_m.x - 2.5) < 1e-9
    assert abs(result.terminal_stop_position_m.y - 1.5) < 1e-9
    second_source = result.tracker_source_instance
    # Once acquired, rotating the camera must not rotate the local course.
    # Express the SAME world gate under the new camera heading (yaw zero).
    clock(13_000_000_000)
    odom(13_000_000_000, x=2.5)
    turned = batch(13_000_000_000, 19, [0.])
    turned.detections[0].pose.position.y = 1.
    turned.detections[0].pose.orientation.x = math.sqrt(.5)
    turned.detections[0].pose.orientation.y = 0.
    before = len(results)
    dp.publish(turned)
    wait(lambda: len(results) > before)
    assert results[-1].prefix_gate_count == 1
    assert abs(results[-1].terminal_stop_position_m.y - 1.5) < 1e-9
    # A takeoff transition also invalidates without inventing completion.
    clock(13_100_000_000)
    sp.publish(String(data='takeoff'))
    wait(lambda: scopes[-1].tracker_source_instance != second_source)
    count = len(scopes)
    sp.publish(String(data='takeoff'))
    spin()
    assert len(scopes) == count
    # Clock rollback cannot silently reuse the fixed clock epoch.
    clock(12_000_000_000)
    wait(lambda: scopes[-1].status == PlannerPreviewScope.STATUS_CLOCK_INVALID)
    assert scopes[-1].tracker_source_instance == 0
    before = len(results)
    clock(14_000_000_000)
    ep.publish(UInt32(data=3))
    odom(14_000_000_000)
    dp.publish(batch(14_000_000_000, 20, [1.]))
    spin()
    assert len(results) == before
    assert not node.count_publishers('/fmu/in/trajectory_setpoint')
    process.terminate()
    process.wait(timeout=5)
    spin(.2)
    config['mission_epoch_preview_enabled'] = False
    path.write_text(yaml.safe_dump({'rolling_minco_shadow': {'ros__parameters': config}}))
    process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
    wait(lambda: node.count_subscribers(base + 'detections') == 1)
    assert node.count_publishers(base + 'scope') == 0
    assert node.count_subscribers(base + 'epoch') == 0
    report = dict(synthetic_gate_vio=True, actual_node=True,
                  synthetic_uncertainty_fixture_only=True,
                  incremental_prefix_counts=prefix_counts,
                  next_epoch_reconfirms_new_target=True, old_pending_and_source_rejected=True,
                  empty_frame_search_turn_uses_current_heading=True,
                  acquired_preview_frame_survives_later_camera_turn=True,
                  duplicate_epoch_and_takeoff_stable=True, late_subscriber_receives_scope=True,
                  clock_rollback_latches_closed=True, disabled_contract_preserved=True,
                  crossing_receipt_produced=False, path_clearance_checked=False)
    (out / 'summary.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
finally:
    process.terminate()
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()
    log.close()
    node.destroy_node()
    rclpy.shutdown()
