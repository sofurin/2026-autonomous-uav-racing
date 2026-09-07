"""Isolated DDS integration test; publishes synthetic sensor events only."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time
from collections import Counter

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt32, String, Bool
from racing_interfaces.msg import FrameBoundaryDiagnostic as D
import yaml


def main():
    args=argparse.ArgumentParser()
    args.add_argument('--executable',required=True)
    args.add_argument('--output',required=True)
    args=args.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='186' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('Run this synthetic test in localhost-only DDS domain 186')
    out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
    config={
        'enabled':True,'source_instance':1001,'world_epoch':1,
        'association.plane_distance_m':.35,'association.support_distance_m':.35,
        'measurement.position_error_m':.005,'measurement.normal_error_rad':.005,
        'openvins.calibration_id':'synthetic-identity-camera',
        'openvins.camera_to_imu_offset_s':0.,'openvins.maximum_bracket_gap_s':.1,
        'openvins.transform_translation_uncertainty_m':.005,
        'openvins.transform_rotation_uncertainty_rad':.005,
        'openvins.maximum_buffered_odometry_samples':128,
    }
    for axis in 'xyz': config['openvins.imu_from_camera_depth_optical.translation.'+axis]=0.
    for axis in 'xyzw': config['openvins.imu_from_camera_depth_optical.rotation.'+axis]=float(axis=='w')
    config_path=out/'config.yaml'
    config_path.write_text(yaml.safe_dump({'frame_boundary_diagnostic':{'ros__parameters':config}}))
    rclpy.init();driver=rclpy.create_node('boundary_diagnostic_fixture')
    qos=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
    records=[]
    sub=driver.create_subscription(D,'/perception/gates/frame_boundary_diagnostic',records.append,qos)
    publishers={
        'info':driver.create_publisher(CameraInfo,'/camera/realsense2_camera/depth/camera_info',10),
        'depth':driver.create_publisher(Image,'/camera/realsense2_camera/depth/image_rect_raw',10),
        'odom':driver.create_publisher(Odometry,'/ov_msckf/odomimu',128),
        'epoch':driver.create_publisher(UInt32,'/offboard_mission/target_epoch',10),
        'shape':driver.create_publisher(String,'/offboard_mission/expected_gate_shape',10),
        'vio':driver.create_publisher(Bool,'/uav/vio_sanity_ok',10),
    }
    log=(out/'node.log').open('w')
    process=subprocess.Popen([args.executable,'--ros-args','--params-file',str(config_path)],stdout=log,stderr=log)
    def pump(seconds):
        until=time.monotonic()+seconds
        while time.monotonic()<until:
            if process.poll() is not None: raise AssertionError('Diagnostic node exited; see node.log')
            rclpy.spin_once(driver,timeout_sec=.01)
    def await_condition(predicate,seconds=5.):
        until=time.monotonic()+seconds
        while not predicate():
            if time.monotonic()>until: raise AssertionError('Timed out waiting for diagnostic condition')
            pump(.03)
    def stamped(message,ns):
        message.header.stamp.sec=ns//1000000000;message.header.stamp.nanosec=ns%1000000000
        return message
    def ns(stamp):return stamp.sec*1000000000+stamp.nanosec
    def publish_pose(timestamp):
        for offset in [-10000000,10000000]:
            odom=stamped(Odometry(),timestamp+offset)
            odom.header.frame_id='global';odom.child_frame_id='imu';odom.pose.pose.orientation.w=1.
            publishers['odom'].publish(odom)
    def frame(bounds,with_pose=True):
        timestamp=driver.get_clock().now().nanoseconds-20000000
        if with_pose: publish_pose(timestamp)
        info=stamped(CameraInfo(),timestamp);info.header.frame_id='camera_depth_optical_frame'
        info.width=848;info.height=480;info.k=[425.,0.,424.,0.,425.,248.,0.,0.,1.]
        publishers['info'].publish(info)
        depth=np.zeros((480,848),dtype=np.uint16)
        if bounds:
            left,right,top,bottom,z=bounds
            y,x=np.indices(depth.shape);xx=(x-424)*z/425;yy=(y-248)*z/425
            inside=(xx>=left)&(xx<=right)&(yy>=top)&(yy<=bottom)
            edge=(xx-left<.08)|(right-xx<.08)|(yy-top<.08)|(bottom-yy<.08)
            depth[inside&edge]=round(z*1000)
        image=stamped(Image(),timestamp);image.header.frame_id=info.header.frame_id
        image.width=848;image.height=480;image.encoding='16UC1';image.step=1696
        image.data=depth.tobytes();publishers['depth'].publish(image)
        pump(.09)
        return image
    stages=[]
    try:
        await_condition(lambda:all(p.get_subscription_count() for p in publishers.values()))
        publishers['shape'].publish(String(data='rectangle'));publishers['vio'].publish(Bool(data=True))
        for epoch,(name,bounds,expected,sides) in enumerate([
            ('complete',(-.6,.6,-.4,.4,2.),D.VIEW_COMPLETE_BOUNDARY,15),
            ('missing_left',(-1.5,.45,-.4,.4,1.),D.VIEW_HORIZONTAL,14),
            ('missing_top',(-.6,.6,-1.,.4,1.),D.VIEW_VERTICAL,11),
            ('corner',(-1.5,.45,-.8,.4,1.),D.VIEW_BOTH,10),
        ],1):
            start=len(records);publishers['epoch'].publish(UInt32(data=epoch));pump(.15)
            for _ in range(5): last_image=frame(bounds)
            emitted=[r for r in records[start:] if r.status==D.STATUS_OBSERVED and r.target_epoch==epoch]
            assert emitted, name+' produced no confirmed diagnostic'
            assert all(r.view_requirement==expected and r.supported_side_mask==sides for r in emitted),name
            assert all(ns(r.source_stamp)==ns(r.pose_stamp)>0 and r.scope_generation>0 for r in emitted)
            stages.append({'name':name,'confirmed_messages':len(emitted),'view_requirement':expected,'sides':sides})
        start=len(records);pump(.65)
        assert any(r.status==D.STATUS_EXPIRED for r in records[start:]),'watchdog did not expire'
        # A late duplicate cannot create a newly confirmed result.
        start=len(records);publishers['depth'].publish(last_image);pump(.1)
        assert not any(r.status==D.STATUS_OBSERVED for r in records[start:])
        assert any(r.status==D.STATUS_REJECTED and r.source_frame_index==0 for r in records[start:])
        # Change target, reject old source geometry, then explicitly publish absence.
        publishers['epoch'].publish(UInt32(data=9));pump(.1)
        start=len(records);publishers['depth'].publish(last_image);pump(.1)
        assert not any(r.status==D.STATUS_OBSERVED for r in records[start:])
        blank=frame(None)
        assert any(r.status==D.STATUS_MISSING and ns(r.source_stamp)==ns(blank.header.stamp) for r in records)
        # Malformed timestamps are rejected without terminating the node or
        # borrowing the last admitted image's frame identity.
        for sec,nanosec in [(-1,0),(1,1000000000)]:
            malformed=Image();malformed.header.frame_id='camera_depth_optical_frame'
            malformed.header.stamp.sec=sec;malformed.header.stamp.nanosec=nanosec
            start=len(records);publishers['depth'].publish(malformed);pump(.1)
            assert any(r.status==D.STATUS_REJECTED and r.source_frame_index==0 for r in records[start:])
        # No upper pose bracket: retain only this pending image, then use its
        # exact event once the bracket arrives. Confirmation still needs 3 frames.
        start=len(records);pending=frame((-.6,.6,-.4,.4,2.),with_pose=False)
        assert any(r.status==D.STATUS_AWAITING_POSE for r in records[start:])
        assert not any(r.status==D.STATUS_OBSERVED for r in records[start:])
        publish_pose(ns(pending.header.stamp));pump(.1)
        assert any(r.status==D.STATUS_TENTATIVE and ns(r.source_stamp)==ns(pending.header.stamp)
                   for r in records[start:])
        frame((-.6,.6,-.4,.4,2.));frame((-.6,.6,-.4,.4,2.))
        assert any(r.status==D.STATUS_OBSERVED and r.target_epoch==9 for r in records[start:])
        publishers['shape'].publish(String(data='circle'));pump(.1)
        assert records[-1].status==D.STATUS_SHAPE_UNSUPPORTED
        publishers['vio'].publish(Bool(data=False));pump(.1)
        assert records[-1].status==D.STATUS_INVALID_INPUT
        assert all(r.diagnostic_only for r in records)
        assert all((r.supported_side_mask|r.unknown_side_mask|r.image_contact_mask)==0 and
                   r.view_requirement==D.VIEW_UNAVAILABLE for r in records if r.status!=D.STATUS_OBSERVED)
        topics=driver.get_publisher_names_and_types_by_node('frame_boundary_diagnostic','/')
        assert {name for name,_ in topics}=={'/parameter_events','/rosout','/perception/gates/frame_boundary_diagnostic'}
        summary={'stages':stages,'messages':len(records),'status_counts':dict(Counter(r.status for r in records)),
                 'cleared_on_expiry_and_epoch':True,'exact_image_pose_stamps':True,
                 'malformed_stamps_rejected':True,'delayed_pose_bracket_recovers':True,
                 'no_control_publishers':True,'diagnostic_publishers':topics}
        (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        print(json.dumps(summary,indent=2))
    finally:
        process.terminate()
        try:process.wait(timeout=5)
        except subprocess.TimeoutExpired:process.kill();process.wait(timeout=5)
        log.close();driver.destroy_node();rclpy.shutdown()

if __name__=='__main__': main()
