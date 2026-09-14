"""Isolated ROS graph check with recorded image payloads; no flight nodes."""
import argparse
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import yaml
from launch_ir_preview import prepare_parameters

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('binary',type=Path);ap.add_argument('analysis',type=Path)
    a=ap.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='179' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('requires isolated ROS_DOMAIN_ID=179 ROS_LOCALHOST_ONLY=1')
    import rclpy
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo,CompressedImage
    from std_msgs.msg import String,UInt32
    params=prepare_parameters(a.analysis/'grid_evidence.json','recorded_replay');params['use_sim_time']=True
    pairs=json.loads((a.analysis/'source_paired_frames_300/pairs.json').read_text())['pairs']
    archived=json.loads((a.analysis/'recorded_camera_metadata.json').read_text())['/camera/realsense2_camera/depth/camera_info']
    expected=[json.loads(l) for l in (a.analysis/'shadow_preview_300.jsonl').read_text().splitlines()]
    rclpy.init();node=rclpy.create_node('ir_preview_verifier');received=[];statuses=[]
    sub=node.create_subscription(String,'/ir_supplemental_preview/evidence',lambda m:received.append(json.loads(m.data)),20)
    status_sub=node.create_subscription(String,'/ir_supplemental_preview/status',lambda m:statuses.append(json.loads(m.data)),10)
    ir_pub=node.create_publisher(CompressedImage,'/ir',10);depth_pub=node.create_publisher(CompressedImage,'/depth',10)
    info_pub=node.create_publisher(CameraInfo,'/depth_info',10);clock_pub=node.create_publisher(Clock,'/clock',10)
    epoch_pub=node.create_publisher(UInt32,'/target_epoch',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def spin(duration):
        end=time.monotonic()+duration
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.002)
    def clock(ns):
        m=Clock();m.clock.sec=ns//10**9;m.clock.nanosec=ns%10**9;clock_pub.publish(m);spin(.015)
    def info(valid=True):
        m=CameraInfo();m.width=archived['width'];m.height=archived['height'];m.header.frame_id=archived['header']['frame_id']
        m.distortion_model=archived['distortion_model'];m.d=archived['d'];m.k=archived['k'];m.r=archived['r'];m.p=archived['p']
        if not valid:m.p[2]+=1.
        info_pub.publish(m);spin(.03)
    def images(pair,delta=0):
        ir=CompressedImage();depth=CompressedImage()
        stamp=pair['ir_source_ns']+delta
        for m,frame in [(ir,'camera_infra1_optical_frame'),(depth,'camera_depth_optical_frame')]:
            m.header.stamp.sec=stamp//10**9;m.header.stamp.nanosec=stamp%10**9;m.header.frame_id=frame
        ir.format='mono8; jpeg compressed';depth.format='16UC1; compressedDepth png'
        ir.data=(a.analysis/'source_paired_frames_300'/pair['ir']).read_bytes()
        depth.data=b'\0'*12+(a.analysis/'source_paired_frames_300'/pair['depth']).read_bytes()
        return ir,depth
    def wait_row(before):
        end=time.monotonic()+3.
        while len(received)==before and time.monotonic()<end:spin(.005)
        if len(received)!=before+1:raise AssertionError(f'expected one output, got {len(received)-before}; status={statuses[-1:]}; sample={len(received)}')
        return received[-1]
    with tempfile.TemporaryDirectory(prefix='ros-ir-test-') as temp:
        temp=Path(temp);config=temp/'params.yaml';config.write_text(yaml.safe_dump({'ir_supplemental_preview':{'ros__parameters':params}}))
        log=open(a.analysis/'ros_ir_preview_process.log','w')
        proc=subprocess.Popen([str(a.binary),'--ros-args','--params-file',str(config)],stdout=log,stderr=subprocess.STDOUT)
        try:
            end=time.monotonic()+8.
            while (ir_pub.get_subscription_count()<1 or depth_pub.get_subscription_count()<1 or info_pub.get_subscription_count()<1 or epoch_pub.get_subscription_count()<1 or clock_pub.get_subscription_count()<1 or node.count_publishers('/ir_supplemental_preview/evidence')<1) and time.monotonic()<end:spin(.02)
            assert ir_pub.get_subscription_count()==1 and proc.poll() is None
            clock(pairs[0]['ir_source_ns']-100_000_000);epoch_pub.publish(UInt32(data=1));info();spin(.05)
            end=time.monotonic()+3.
            while (not statuses or not statuses[-1]['info_valid']) and time.monotonic()<end:info();spin(.02)
            assert statuses and statuses[-1]['info_valid'], statuses[-1:]
            for pair,old in zip(pairs,expected):
                clock(pair['ir_source_ns']+30_000_000);ir,depth=images(pair);before=len(received)
                ir_pub.publish(ir);depth_pub.publish(depth);row=wait_row(before)
                assert row['control_authority']=='none' and row['registration_scope']=='recorded_replay'
                assert row['source_camera_ns']==str(pair['ir_source_ns'])==row['depth_source_ns']
                assert row['processing_ordinal']==str(pair['id'])
                assert len(row['baseline_obstacles'])==len(old['baseline_obstacles'])
                for actual,wanted in zip(row['baseline_obstacles'],old['baseline_obstacles']):
                    assert actual['kind']==wanted['kind'] and actual['partial']==wanted['partial']
                    assert all(abs(x-y)<1e-9 for field in ['center','normal'] for x,y in zip(actual[field],wanted[field]))
                assert len(row['supplemental_candidates'])==len(old['supplemental_candidates'])
                for actual,wanted in zip(row['supplemental_candidates'],old['supplemental_candidates']):
                    assert all(abs(x-y)<1e-9 for x,y in zip(actual['center'],wanted['geometry']['center']))
            baseline_rows=copy.deepcopy(received)
            # Reject an exact-pair mismatch, expired data, changed projection and an epoch-straddling pair.
            base=pairs[-1]['ir_source_ns']+1_000_000_000
            def fresh_pair(ns):return images(pairs[-1],ns-pairs[-1]['ir_source_ns'])
            clock(base+30_000_000);ir,depth=fresh_pair(base);depth.header.stamp.nanosec+=1
            before=len(received);ir_pub.publish(ir);depth_pub.publish(depth);spin(.15);assert len(received)==before
            base+=1_000_000_000;clock(base+200_000_000);ir,depth=fresh_pair(base)
            ir_pub.publish(ir);depth_pub.publish(depth);spin(.1);assert len(received)==before
            base+=1_000_000_000;clock(base+30_000_000);info(False);ir,depth=fresh_pair(base)
            ir_pub.publish(ir);depth_pub.publish(depth);spin(.1);assert len(received)==before
            base+=1_000_000_000;clock(base-10_000_000);info();clock(base+30_000_000);ir,depth=fresh_pair(base)
            ir_pub.publish(ir);spin(.03);epoch_pub.publish(UInt32(data=2));spin(.03);depth_pub.publish(depth);spin(.1);assert len(received)==before
            base+=1_000_000_000;clock(base+30_000_000);ir,depth=fresh_pair(base)
            ir_pub.publish(ir);depth_pub.publish(depth);row=wait_row(before);assert row['observed_mission_epoch']=='2'
            # A backwards /clock reset clears source watermarks and queued evidence.
            clock(pairs[0]['ir_source_ns']-100_000_000);spin(.03)
            clock(pairs[0]['ir_source_ns']+30_000_000);ir,depth=images(pairs[0]);before=len(received)
            ir_pub.publish(ir);depth_pub.publish(depth);row=wait_row(before)
            assert row['source_camera_ns']==str(pairs[0]['ir_source_ns']) and row['mission_epoch_seen']==0
            topics=node.get_topic_names_and_types();assert not any(name.startswith('/fmu/') for name,_ in topics)
            result=dict(ros_graph='isolated domain 179, localhost only',recorded_images_processed=len(baseline_rows),
                supplemental_frames=sum(bool(r['supplemental_candidates']) for r in baseline_rows),
                exact_pair_mismatch_rejected=True,stale_pair_rejected=True,changed_projection_rejected=True,
                epoch_straddling_pair_rejected=True,fresh_pair_after_epoch_change_accepted=True,backwards_clock_recovery=True,
                control_topics_present=False,control_authority='none',scope='ROS runtime with recorded payloads, not flight load')
            (a.analysis/'ros_ir_preview_validation.json').write_text(json.dumps(result,indent=2)+'\n')
            (a.analysis/'ros_ir_preview_rows.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in baseline_rows))
            print(json.dumps(result,indent=2))
        finally:
            proc.send_signal(signal.SIGINT)
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:proc.kill();proc.wait()
            log.close();node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
