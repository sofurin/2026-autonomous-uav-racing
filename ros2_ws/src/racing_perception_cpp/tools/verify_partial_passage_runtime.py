"""Isolated ROS transport/lifecycle check; never starts a flight controller."""
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String, UInt32
from racing_interfaces.msg import PartialPassageAssessment as Assessment

assert os.environ.get('ROS_DOMAIN_ID') == '181'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
binary, data_directory, output_directory = sys.argv[1:]
data = Path(data_directory)
output = Path(output_directory)
output.mkdir(parents=True, exist_ok=True)
metadata = json.loads((data / 'frames.json').read_text())
events = json.loads((data / 'context.json').read_text())
profile = dict(assessment_enabled=True, use_sim_time=True,
    model_profile='assumed-20260905-offline-only', assumed_outer_width_m=1.6,
    assumed_outer_heights_m=[0.9, 1.0, 1.1], assumed_opening_width_m=1.2,
    assumed_opening_height_m=0.7, assumed_plane_body_width_m=0.4,
    assumed_plane_body_height_m=0.4, assumed_pose_error_m=0.02,
    assumed_tracking_error_m=0.02, assumed_safety_margin_m=0.05,
    validity_timeout_s=0.5)


def zero_geometry(message):
    assert not message.feasible_polygon
    for point in (message.plane_pose.position, message.preferred_point, message.target_point):
        assert (point.x, point.y, point.z) == (0.0, 0.0, 0.0)
    q = message.plane_pose.orientation
    assert (q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 0.0)


def verify_region(message):
    assert message.assessment_only
    if message.status != Assessment.STATUS_CONDITIONAL_REGION:
        zero_geometry(message)
        return
    assert message.region_candidate_count == 1
    assert 3 <= len(message.feasible_polygon) <= 32
    assert list(message.assumed_outer_heights_m) == [0.9, 1.0, 1.1]
    q = message.plane_pose.orientation
    assert abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1) < 1e-8
    ux = (1-2*(q.y*q.y+q.z*q.z), 2*(q.x*q.y+q.z*q.w), 2*(q.x*q.z-q.y*q.w))
    uy = (2*(q.x*q.y-q.z*q.w), 1-2*(q.x*q.x+q.z*q.z), 2*(q.y*q.z+q.x*q.w))
    normal = (2*(q.x*q.z+q.y*q.w), 2*(q.y*q.z-q.x*q.w), 1-2*(q.x*q.x+q.y*q.y))
    centre = message.plane_pose.position
    def project(point):
        offset = (point.x-centre.x, point.y-centre.y, point.z-centre.z)
        assert all(math.isfinite(v) for v in offset)
        assert abs(sum(a*b for a, b in zip(offset, normal))) < 1e-7
        return tuple(sum(a*b for a, b in zip(offset, axis)) for axis in (ux, uy))
    polygon = [project(p) for p in message.feasible_polygon]
    target = project(message.target_point)
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        cross = (b[0]-a[0])*(target[1]-a[1]) - (b[1]-a[1])*(target[0]-a[0])
        assert cross >= -1e-8


class Session:
    def __init__(self, label, parameters):
        self.label = label
        self.namespace = '/passage_probe/' + label
        self.received = []
        self.last_index = 0
        self.ns = 0
        params = dict(parameters)
        for field, suffix in [('depth_topic', 'depth'), ('camera_info_topic', 'info'),
                              ('target_epoch_topic', 'epoch'), ('mission_state_topic', 'state'),
                              ('expected_shape_topic', 'shape'), ('assessment_topic', 'assessment')]:
            params[field] = self.namespace + '/' + suffix
        import yaml
        paramfile = output / (label + '.yaml')
        paramfile.write_text(yaml.safe_dump({self.namespace + '/partial_passage_assessment':
                                           {'ros__parameters': params}}))
        self.log = (output / (label + '.log')).open('w')
        self.process = subprocess.Popen([binary, '--ros-args', '--params-file', str(paramfile),
            '-r', '__ns:=' + self.namespace], stdout=self.log, stderr=subprocess.STDOUT)
        self.node = Node('verification_' + label)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.depth = self.node.create_publisher(Image, params['depth_topic'], qos)
        self.info = self.node.create_publisher(CameraInfo, params['camera_info_topic'], qos)
        self.epoch = self.node.create_publisher(UInt32, params['target_epoch_topic'], qos)
        self.state = self.node.create_publisher(String, params['mission_state_topic'], qos)
        self.shape = self.node.create_publisher(String, params['expected_shape_topic'], qos)
        self.clock = self.node.create_publisher(Clock, '/clock', qos)
        self.sub = self.node.create_subscription(Assessment, params['assessment_topic'],
            self.received.append, QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        try:
            self.wait(lambda: self.node.count_subscribers(params['depth_topic']) == 1 and
                      self.node.count_subscribers(params['target_epoch_topic']) == 1 and
                      self.node.count_subscribers(params['camera_info_topic']) == 1 and
                      self.node.count_subscribers('/clock') == 1 and self.received, 15)
        except Exception:
            self.close()
            raise
        self.settle(.2)
        # This assessment process must not masquerade as a legacy guidance producer.
        assert self.node.count_publishers('/perception/square_gate/guidance_error') == 0
        assert self.node.count_publishers('/perception/square_gate/pose') == 0

    def wait(self, predicate, seconds=5):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.process.poll() is not None:
                raise RuntimeError('Assessment exited; inspect ' + self.label + '.log')
            if predicate():
                return
            rclpy.spin_once(self.node, timeout_sec=.005)
        raise TimeoutError('Condition timed out in ' + self.label + '; last results=' +
                           repr([(m.source_frame_index, m.status) for m in self.received[-5:]]))

    def settle(self, seconds=.02):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.003)

    def set_clock(self, ns):
        self.ns = ns
        message = Clock()
        message.clock.sec, message.clock.nanosec = divmod(ns, 10**9)
        self.clock.publish(message)
        self.settle()

    def send_info(self):
        info = CameraInfo()
        info.width, info.height = 848, 480
        info.header.frame_id = 'camera_depth_optical_frame'
        info.k = [425.87762451171875, 0., 424.7430114746094, 0., 425.87762451171875, 248.15628051757812, 0., 0., 1.]
        self.info.publish(info)
        self.settle()

    def send_image(self, raw, ns=None, encoding='16UC1'):
        if ns is None:
            ns = self.ns + 100_000_000
            self.set_clock(ns)
        h, w = struct.unpack('<ii', raw[:8])
        image = Image()
        image.header.stamp.sec, image.header.stamp.nanosec = divmod(ns, 10**9)
        image.header.frame_id = 'camera_depth_optical_frame'
        image.width, image.height, image.step = w, h, 2*w
        image.encoding, image.data = encoding, raw[8:]
        previous = self.last_index
        self.depth.publish(image)
        self.wait(lambda: any(m.source_frame_index > previous for m in self.received))
        message = next(m for m in reversed(self.received) if m.source_frame_index > previous)
        self.last_index = message.source_frame_index
        verify_region(message)
        return message

    def expect_event(self, status, action):
        start = len(self.received)
        action()
        self.wait(lambda: any(m.status == status for m in self.received[start:]))
        message = next(m for m in reversed(self.received[start:]) if m.status == status)
        zero_geometry(message)
        return message

    def close(self):
        if self.log.closed:
            return
        self.process.terminate()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.log.close()
        self.node.destroy_node()


def synthetic_two_frames():
    pixels = bytearray(848*480*2)
    for v in range(480):
        y = (v-248.15628051757812)*2/425.87762451171875 + 1.0
        if abs(y) > .5:
            continue
        for u in range(848):
            x = (u-424.7430114746094)*2/425.87762451171875
            for centre in (-.9, .9):
                local_x = x-centre
                if abs(local_x) <= .8 and (abs(local_x) >= .72 or abs(y) >= .42):
                    struct.pack_into('<H', pixels, 2*(v*848+u), 2000)
                    break
    return struct.pack('<ii', 480, 848) + pixels


rclpy.init()
session = None
report = {}
try:
    session = Session('enabled', profile)
    first_ns = metadata['frames'][0]['header_ns']
    session.set_clock(first_ns)
    session.send_info()
    assert session.send_image(struct.pack('<iiH', 1, 1, 0), first_ns).status == Assessment.STATUS_INVALID_INPUT
    last_state = last_epoch = None
    snapshots = []
    for frame in metadata['frames']:
        session.set_clock(frame['header_ns'])
        epoch = [e['value'] for e in events['target_epoch'] if e['t'] <= frame['t']][-1]
        state = [e['value'] for e in events['state'] if e['t'] <= frame['t']][-1]
        if epoch != last_epoch:
            session.epoch.publish(UInt32(data=epoch))
            last_epoch = epoch
        if state != last_state:
            session.state.publish(String(data=state))
            last_state = state
        session.settle()
        message = session.send_image((data/frame['file']).read_bytes(), frame['header_ns'])
        assert message.header.stamp.sec*10**9 + message.header.stamp.nanosec == frame['header_ns']
        assert message.target_epoch == epoch
        snapshots.append({'t': frame['t'], 'status': message.status,
            'candidate_count': message.region_candidate_count,
            'polygon_vertices': len(message.feasible_polygon),
            'target': [message.target_point.x, message.target_point.y, message.target_point.z]})
    (output/'frames.json').write_text(json.dumps(snapshots, indent=2))
    report['frames'] = len(snapshots)
    report['conditional_frames'] = sum(r['status'] == Assessment.STATUS_CONDITIONAL_REGION for r in snapshots)
    # Exact regression membership for this recorded input/profile, not a gate
    # truth label or accuracy score. Post direction rejects 289.030 (opposing
    # columns), and resolves the old two-direction ambiguity at 289.229/289.429.
    # All three declared heights still participate in each joint region.
    expected_path = Path(__file__).resolve().parents[1] / 'test/fixtures/partial_regions_20260905.expected'
    expected = set(expected_path.read_text().splitlines())
    actual = {frame['file'] for frame, row in zip(metadata['frames'], snapshots)
              if row['status'] == Assessment.STATUS_CONDITIONAL_REGION}
    assert report['frames'] == 195 and len(expected) == 75
    assert actual == expected, {'missing': sorted(expected-actual), 'unexpected': sorted(actual-expected)}
    positive = (data/'frame_00296.436.depth.bin').read_bytes()
    assert session.send_image(positive).status == Assessment.STATUS_CONDITIONAL_REGION
    session.expect_event(Assessment.STATUS_STALE, lambda: None)
    late_results = []
    late_sub = session.node.create_subscription(Assessment, session.namespace + '/assessment',
        late_results.append, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
    session.wait(lambda: late_results)
    assert late_results[-1].status == Assessment.STATUS_STALE
    zero_geometry(late_results[-1])
    session.node.destroy_subscription(late_sub)
    assert session.send_image(positive).status == Assessment.STATUS_CONDITIONAL_REGION
    session.set_clock(session.ns + 600_000_000)
    session.wait(lambda: session.received[-1].status == Assessment.STATUS_STALE)
    zero_geometry(session.received[-1])
    assert session.send_image(positive, session.ns-600_000_000).status == Assessment.STATUS_INVALID_INPUT
    assert session.send_image(positive).status == Assessment.STATUS_CONDITIONAL_REGION
    old_stamp = session.ns
    session.set_clock(session.ns + 50_000_000)
    session.expect_event(Assessment.STATUS_TARGET_CHANGED, lambda: session.epoch.publish(UInt32(data=2)))
    assert session.send_image(positive, old_stamp).status == Assessment.STATUS_INVALID_INPUT
    assert session.send_image(positive).status == Assessment.STATUS_CONDITIONAL_REGION
    session.set_clock(session.ns + 50_000_000)
    session.expect_event(Assessment.STATUS_MISSION_RESET, lambda: session.state.publish(String(data='takeoff')))
    assert session.send_image(positive).status == Assessment.STATUS_CONDITIONAL_REGION
    blank = positive[:8] + bytes(len(positive)-8)
    assert session.send_image(blank).status == Assessment.STATUS_NO_REGION
    assert session.send_image(positive).status == Assessment.STATUS_CONDITIONAL_REGION
    assert session.send_image(positive, session.ns).status == Assessment.STATUS_INVALID_INPUT
    assert session.send_image(positive).status == Assessment.STATUS_CONDITIONAL_REGION
    assert session.send_image(positive, encoding='32FC1').status == Assessment.STATUS_INVALID_INPUT
    assert session.send_image(positive).status == Assessment.STATUS_CONDITIONAL_REGION
    session.expect_event(Assessment.STATUS_TARGET_CHANGED, lambda: session.shape.publish(String(data='circle')))
    assert session.send_image(positive).status == Assessment.STATUS_NO_REGION
    session.expect_event(Assessment.STATUS_TARGET_CHANGED, lambda: session.shape.publish(String(data='unknown')))
    assert session.send_image(positive).status == Assessment.STATUS_CONDITIONAL_REGION
    ambiguous = session.send_image(synthetic_two_frames())
    assert ambiguous.status == Assessment.STATUS_AMBIGUOUS and ambiguous.region_candidate_count == 2
    report['lifecycle_checks'] = ['steady expiry', 'late subscriber gets cleared result',
        'ROS source-age expiry', 'epoch invalidation', 'delayed old image',
        'mission reset', 'empty depth', 'duplicate image', 'unsupported encoding',
        'expected shape change', 'ambiguous two frames', 'no legacy publishers']
    session.close()
    session = Session('disabled', {'use_sim_time': True})
    session.set_clock(10**12)
    assert session.send_image(positive).status == Assessment.STATUS_DISABLED
    report['default_disabled'] = True
    session.close()
    high_error = dict(profile, assumed_pose_error_m=.03, assumed_tracking_error_m=.03)
    session = Session('empty', high_error)
    session.set_clock(10**12)
    session.send_info()
    session.epoch.publish(UInt32(data=0))
    session.settle()
    assert session.send_image(positive).status == Assessment.STATUS_NO_REGION
    report['larger_error_rejects_region'] = True
    session.close()
    missing = subprocess.run([binary, '--ros-args', '-p', 'assessment_enabled:=true'],
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
    (output/'missing_profile.log').write_bytes(missing.stdout)
    assert missing.returncode != 0 and b'explicit finite physical model' in missing.stdout
    report['enabled_without_assumptions_rejected'] = True
    (output/'summary.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2), flush=True)
finally:
    if session is not None:
        session.close()
    rclpy.shutdown()
