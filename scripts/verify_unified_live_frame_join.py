#!/usr/bin/env python3
"""Isolated, synthetic ROS node regression; never run on a hardware ROS domain.

Usage: ROS_DOMAIN_ID=183 ROS_LOCALHOST_ONLY=1 python3 this.py NODE CONFIG OUTPUT
The test publishes only synthetic camera products, VIO, scope, and /clock.
"""
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from racing_interfaces.msg import GateDetectionArray, PartialPassageAssessment, UnifiedPassageShadow
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String, UInt32
import yaml


def main():
    if not (100 <= int(os.environ.get('ROS_DOMAIN_ID', '0')) <= 200 and
            os.environ.get('ROS_LOCALHOST_ONLY') == '1'):
        raise RuntimeError('Require a dedicated localhost-only test ROS domain in [100, 200]')
    executable, config_path, output_path = sys.argv[1:]
    output = Path(output_path)
    output.mkdir(parents=True, exist_ok=True)
    config = yaml.safe_load(Path(config_path).read_text())
    p = config['unified_passage_shadow']['ros__parameters']
    p.update(enabled=True, use_sim_time=True)
    p['openvins.camera_to_imu_offset_s'] = 0.0
    p['openvins.calibration_id'] = 'synthetic-frame-join-test'
    for kind, axes in [('translation', 'xyz'), ('rotation', 'xyzw')]:
        for axis in axes:
            p[f'openvins.imu_from_camera_depth_optical.{kind}.{axis}'] = float(axis == 'w')
    params = output / 'params.yaml'
    params.write_text(yaml.safe_dump(config))
    log = (output / 'node.log').open('w')
    process = subprocess.Popen([executable, '--ros-args', '--params-file', str(params)], stdout=log, stderr=subprocess.STDOUT)
    rclpy.init()
    node = rclpy.create_node('isolated_unified_frame_join_test')
    qos = QoSProfile(depth=64, reliability=ReliabilityPolicy.RELIABLE)
    latched = QoSProfile(depth=64, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs = {
        'clock': node.create_publisher(Clock, '/clock', qos),
        'epoch': node.create_publisher(UInt32, '/offboard_mission/target_epoch', qos),
        'shape': node.create_publisher(String, '/offboard_mission/expected_gate_shape', qos),
        'odom': node.create_publisher(Odometry, '/ov_msckf/odomimu', qos),
        'partial': node.create_publisher(PartialPassageAssessment, '/perception/gates/partial_passage_assessment', latched),
        'full': node.create_publisher(GateDetectionArray, '/perception/gates/detections', qos),
    }
    results = []
    sub = node.create_subscription(UnifiedPassageShadow, '/planning/shadow/unified_passage_result', results.append, latched)

    def spin(duration=.025):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.005)

    def stamp(ns):
        from builtin_interfaces.msg import Time
        return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)

    def set_clock(ns):
        pubs['clock'].publish(Clock(clock=stamp(ns)))
        spin(.015)

    try:
        deadline = time.monotonic() + 6.
        while time.monotonic() < deadline and any(pub.get_subscription_count() == 0 for pub in pubs.values()):
            set_clock(10_000_000_000)
        assert all(pub.get_subscription_count() for pub in pubs.values()), 'Node inputs did not discover'
        pubs['epoch'].publish(UInt32(data=1)); pubs['shape'].publish(String(data='rectangle'))
        spin(.1)
        last_odom = 0
        events = []
        for i in range(1, 26):
            ns = 10_000_000_000 + i * 50_000_000
            set_clock(ns + 30_000_000)
            odom = Odometry(); odom.header.frame_id = 'global'; odom.child_frame_id = 'imu'
            odom.pose.pose.orientation.w = 1.0
            for t in (ns - 10_000_000, ns + 10_000_000):
                if t > last_odom:
                    odom.header.stamp = stamp(t); pubs['odom'].publish(odom); last_odom = t
            a = PartialPassageAssessment(); a.header.stamp = stamp(ns); a.header.frame_id = 'camera_depth_optical_frame'
            a.source_frame_index = 100+i; a.target_epoch = 1
            a.status = a.STATUS_CONDITIONAL_REGION; a.assessment_only = True; a.model_profile = 'synthetic-test'
            a.assumed_outer_width_m=1.6; a.assumed_outer_heights_m=[.9,1.,1.1]
            a.assumed_opening_width_m=1.2; a.assumed_opening_height_m=.7
            a.assumed_plane_body_width_m=a.assumed_plane_body_height_m=.4
            a.assumed_pose_error_m=a.assumed_tracking_error_m=.02; a.assumed_safety_margin_m=.05
            a.max_source_age_s=.5; a.region_candidate_count=1
            a.plane_pose.position.z=2.; a.plane_pose.orientation.x=1.; a.plane_pose.orientation.w=0.
            a.target_point.z=a.preferred_point.z=2.
            a.feasible_polygon=[Point(x=x,y=y,z=2.) for x,y in [(-.3,.05),(.3,.05),(.3,-.05),(-.3,-.05)]]
            b=GateDetectionArray(); b.header=copy.deepcopy(a.header)
            # Two already missed callbacks, then another miss on each side.
            b.source_frame_index=102+i+(i>=9)-(i>=16)
            b.source_image_width=b.roi.width=640; b.source_image_height=b.roi.height=480
            b.is_full_frame=True; b.valid_depth_fraction=1.; b.evaluated_shape_mask=3
            if i == 9:  # Partial product absent; its subsequent counter stays monotonic.
                pubs['full'].publish(b)
            elif i == 16:
                pubs['partial'].publish(a)
            else:
                if i == 20: b.header.stamp.nanosec += 1  # Equal counters never justify cross-image pairing.
                for key, msg in ([('full',b),('partial',a)] if i % 2 else [('partial',a),('full',b)]):
                    pubs[key].publish(msg)
                if i != 20: events.append(a.source_frame_index)
            spin(.055)
        spin(.15)
        process.send_signal(signal.SIGINT); process.wait(timeout=5); log.close()
        text=(output/'node.log').read_text()
        joined=[]
        import re
        for match in re.finditer(r'stage=unified_image .*?source_frame=(\d+)',text): joined.append(int(match.group(1)))
        assert set(events) <= set(joined), f'Expected exact-image joins missing: {sorted(set(events)-set(joined))}'
        assert not {109,116,120} & set(joined), 'Joined an absent or different image'
        assert all(m.shadow_only and m.candidate_only and not m.path_clearance_checked and not m.crossing_authorized for m in results)
        candidates=[m.source_frame_index for m in results if m.status==m.STATUS_CANDIDATE_BUILT]
        assert candidates and max(candidates)>120, 'Did not resume candidate production after misses'
        report={'joined_partial_indices':joined,'candidate_partial_indices':candidates,'result_count':len(results),'passed':True}
        (output/'result.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report))
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT); process.wait(timeout=5)
        log.close(); node.destroy_subscription(sub); node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
