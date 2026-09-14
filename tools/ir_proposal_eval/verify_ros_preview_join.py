"""Recorded images through production depth detector, IR producer and preview join.
Isolated ROS only; no flight commands. Clock advances at playback speed.
"""
import argparse, json, os, signal, subprocess, tempfile, time
from pathlib import Path
import cv2, yaml
from launch_ir_preview import prepare_parameters

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('build',type=Path);ap.add_argument('analysis',type=Path);ap.add_argument('output',type=Path)
    ap.add_argument('--depth-binary',type=Path,required=True)
    a=ap.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID')=='179' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    import rclpy
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo,CompressedImage,Image
    from std_msgs.msg import UInt32,UInt32MultiArray,String
    from rosgraph_msgs.msg import Clock
    from racing_interfaces.msg import GateDetectionArray
    a.output.mkdir(parents=True,exist_ok=True)
    pairs=json.loads((a.analysis/'source_paired_frames_300/pairs.json').read_text())['pairs']
    archived=json.loads((a.analysis/'recorded_camera_metadata.json').read_text())['/camera/realsense2_camera/depth/camera_info']
    prepared=[]
    for pair in pairs:
        t=pair['ir_source_ns'];ir=CompressedImage();depth=CompressedImage();raw=Image()
        for m,frame in [(ir,'camera_infra1_optical_frame'),(depth,'camera_depth_optical_frame'),(raw,'camera_depth_optical_frame')]:
            m.header.stamp.sec=t//10**9;m.header.stamp.nanosec=t%10**9;m.header.frame_id=frame
        ir.format='mono8; jpeg compressed';depth.format='16UC1; compressedDepth png'
        ir.data=(a.analysis/'source_paired_frames_300'/pair['ir']).read_bytes()
        payload=(a.analysis/'source_paired_frames_300'/pair['depth']).read_bytes();depth.data=b'\0'*12+payload
        import numpy as np
        mat=cv2.imdecode(np.frombuffer(payload,dtype=np.uint8),cv2.IMREAD_UNCHANGED)
        raw.height,raw.width=mat.shape;raw.encoding='16UC1';raw.step=raw.width*2;raw.data=mat.tobytes()
        prepared.append((ir,depth,raw))
    params=prepare_parameters(a.analysis/'grid_evidence.json','recorded_replay')
    params['publish_planner_candidates']=True
    depth_params=dict(use_sim_time=True,depth_topic='/raw_depth',camera_info_topic='/depth_info',
        processing_rate_hz=120.,enable_circle_detection=True,full_frame_batch_every_frame=True,
        max_depth_m=4.5,pixel_stride=6,min_cluster_points=25,min_frame_score=.18,
        expected_opening_width_m=1.2,expected_opening_height_m=.7,max_aspect_ratio_log_error=.25,
        min_outer_opening_scale=1.1)
    rclpy.init();node=rclpy.create_node('preview_join_verifier')
    base={};joined={};extras={};rows=[];received_ns={};duplicates=[]
    def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
    current=0
    def collect(store,m):
        t=stamp(m)
        if t in store:duplicates.append(t)
        store[t]=m
        if store is joined:received_ns[t]=current
    sensor_qos=QoSProfile(depth=100,reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(GateDetectionArray,'/perception/gates/detections',lambda m:collect(base,m),sensor_qos)
    node.create_subscription(GateDetectionArray,'/preview_detections',lambda m:collect(joined,m),sensor_qos)
    node.create_subscription(GateDetectionArray,'/ir_supplemental_preview/candidates',lambda m:collect(extras,m),100)
    node.create_subscription(String,'/ir_supplemental_preview/evidence',lambda m:rows.append(json.loads(m.data)),100)
    irpub=node.create_publisher(CompressedImage,'/ir',10);deppub=node.create_publisher(CompressedImage,'/depth',10)
    rawpub=node.create_publisher(Image,'/raw_depth',10);infopub=node.create_publisher(CameraInfo,'/depth_info',10)
    clkpub=node.create_publisher(Clock,'/clock',10)
    epochpub=node.create_publisher(UInt32,'/target_epoch',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    resetpub=node.create_publisher(UInt32MultiArray,'/reset_counters',10)
    def spin(duration):
        end=time.monotonic()+duration
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.001)
    def clock(t):
        nonlocal current
        current=t;m=Clock();m.clock.sec=t//10**9;m.clock.nanosec=t%10**9;clkpub.publish(m)
    info=CameraInfo();info.width=archived['width'];info.height=archived['height'];info.header.frame_id=archived['header']['frame_id']
    info.distortion_model=archived['distortion_model'];info.d=archived['d'];info.k=archived['k'];info.r=archived['r'];info.p=archived['p']
    processes=[];logs=[]
    with tempfile.TemporaryDirectory(prefix='ir-join-ros-') as tmp:
        tmp=Path(tmp);cfg=tmp/'ir.yaml';cfg.write_text(yaml.safe_dump({'ir_supplemental_preview':{'ros__parameters':params}}))
        dcfg=tmp/'depth.yaml';dcfg.write_text(yaml.safe_dump({'square_gate_detector':{'ros__parameters':depth_params}}))
        commands=[
            [str(a.depth_binary),'--ros-args','--params-file',str(dcfg)],
            [str(a.build/'ros_ir_preview'),'--ros-args','--params-file',str(cfg)],
            [str(a.build/'ros_preview_join'),'--ros-args','-p','use_sim_time:=true','-r','baseline:=/perception/gates/detections','-r','supplemental:=/ir_supplemental_preview/candidates']]
        try:
            for i,cmd in enumerate(commands):
                f=open(a.output/f'node_{i}.log','w');logs.append(f);processes.append(subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT))
            deadline=time.monotonic()+10
            while (irpub.get_subscription_count()<1 or rawpub.get_subscription_count()<1 or clkpub.get_subscription_count()<3 or resetpub.get_subscription_count()<2) and time.monotonic()<deadline:spin(.02)
            assert all(p.poll() is None for p in processes)
            t0=pairs[0]['ir_source_ns'];clock(t0-100_000_000);spin(.05)
            epochpub.publish(UInt32(data=1));resetpub.publish(UInt32MultiArray(data=[0]*5));infopub.publish(info);spin(.2)
            wall=time.monotonic();i=0
            while i<len(prepared) or time.monotonic()-wall<(pairs[-1]['ir_source_ns']-t0)/1e9+.3:
                elapsed=time.monotonic()-wall;clock(t0+30_000_000+int(elapsed*1e9))
                while i<len(prepared) and elapsed>=(pairs[i]['ir_source_ns']-t0)/1e9:
                    ir,dep,raw=prepared[i];rawpub.publish(raw);irpub.publish(ir);deppub.publish(dep);i+=1
                spin(.002)
            spin(.1)
            assert not duplicates,duplicates
            assert joined and all(t in base for t in joined)
            changed=[]
            for t,m in joined.items():
                b=base[t];assert m.header==b.header and m.source_frame_index==b.source_frame_index
                assert m.detections[:len(b.detections)]==list(b.detections)
                if len(m.detections)>len(b.detections):changed.append(t)
                else:assert m==b,(m,b)
            assert changed,'no supplemental observation traversed actual ROS join'
            assert not any(name.startswith('/fmu/in/') for name,_ in node.get_topic_names_and_types())
            def geometry(d):
                p=d.pose.position;q=d.pose.orientation
                return dict(kind='circle' if d.shape==2 else 'square',quality=float(d.geometry_confidence),partial=bool(d.is_partial),
                    center=[p.x,p.y,p.z],normal=[2*(q.x*q.z+q.w*q.y),2*(q.y*q.z-q.w*q.x),1-2*(q.x*q.x+q.y*q.y)])
            by_stamp={p['ir_source_ns']:p for p in pairs}
            exported=[]
            for t,m in sorted(joined.items()):
                n=len(base[t].detections)
                exported.append(dict(source_sample_index=by_stamp[t]['id'],baseline_obstacles=[geometry(d) for d in base[t].detections],
                    supplemental_candidates=[dict(geometry=geometry(d)) for d in m.detections[n:]],observed_delivery_age_s=(received_ns[t]-t)/1e9))
            result=dict(scope='local 1x recorded-image ROS pipeline, not NUC flight load',input_frames=len(pairs),
                baseline_frames=len(base),joined_frames=len(joined),ir_completed_frames=len(extras),
                supplemented_frame_ids=[by_stamp[t]['id'] for t in sorted(changed)],
                baseline_frames_without_output=len(set(base)-set(joined)),duplicate_outputs=0,
                baseline_geometry_preserved=True,unchanged_frames_all_fields_equal=True,
                max_observed_delivery_age_s=max((received_ns[t]-t)/1e9 for t in joined))
            (a.output/'ros_join_result.json').write_text(json.dumps(result,indent=2)+'\n')
            (a.output/'ros_join_rows.json').write_text(json.dumps(exported,indent=2)+'\n')
            (a.output/'producer_rows.json').write_text(json.dumps(rows)+'\n');print(json.dumps(result,indent=2))
        finally:
            for p in processes:
                p.send_signal(signal.SIGINT)
            for p in processes:
                try:p.wait(timeout=5)
                except subprocess.TimeoutExpired:p.kill();p.wait()
            for f in logs:f.close()
            node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
