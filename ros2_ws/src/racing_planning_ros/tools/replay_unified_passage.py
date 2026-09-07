"""Replay the recorded subset with two detectors and ONE unified shadow planner.

No vehicle commands. Supply the dataset root, slowdown rate and output directory
name; optional binary paths select an isolated offline build. Uses domain 183.
"""
import argparse, array, json, os, subprocess, sys, time
from pathlib import Path
import cv2, numpy as np, yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from racing_interfaces.msg import PartialPassageAssessment, GateDetectionArray, UnifiedPassageShadow
from passage_subset import Subset
from ament_index_python.packages import get_package_prefix

assert os.environ.get('ROS_DOMAIN_ID')=='183' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('root',type=Path)
parser.add_argument('rate',type=float)
parser.add_argument('run')
parser.add_argument('--perception-prefix',type=Path)
parser.add_argument('--planning-binary',type=Path)
parser.add_argument('--begin-offset-s',type=float,default=267.)
parser.add_argument('--end-offset-s',type=float,default=365.)
parser.add_argument('--partial-profile',type=Path)
parser.add_argument('--shadow-profile',type=Path)
parser.add_argument('--lookahead-detection-divisor',type=int,choices=range(1,31),
    help='Offline detector scheduling comparison; omit to preserve recorded parameters.')
parser.add_argument('--full-frame-batch-every-frame',action='store_true',
    help='Supplement batch scan coverage while retaining recorded legacy scan scheduling.')
args=parser.parse_args()
assert 0<args.rate<=1
root=args.root;dataset=Subset(root/'subset.tar');base='/real_passage_probe/'
rate=args.rate;outroot=root/args.run;outroot.mkdir(exist_ok=True)
perception=args.perception_prefix or Path(get_package_prefix('racing_perception_cpp'))
planning=args.planning_binary or Path(get_package_prefix('racing_planning_ros'))/'lib/racing_planning_ros/unified_passage_shadow_node'
parameters=json.loads((root/'recorded_parameters.json').read_text())
old=parameters['/square_gate_detector']
profile_path=args.partial_profile or root.parent/'passage_shadow_20260905/partial_passage_assessment.yaml'
profile=yaml.safe_load(profile_path.read_text())['partial_passage_assessment']['ros__parameters']
camera_params={k:base+v for k,v in dict(depth_topic='depth',camera_info_topic='info',
    target_epoch_topic='epoch',mission_state_topic='state',expected_shape_topic='shape').items()}
profile.update(camera_params,assessment_topic=base+'assessment',use_sim_time=True)
old=dict(old,use_sim_time=True,**camera_params)
if args.lookahead_detection_divisor is not None:
    old['lookahead_detection_divisor']=args.lookahead_detection_divisor
if args.full_frame_batch_every_frame:
    old['full_frame_batch_every_frame']=True
for key in list(old):
    if key.endswith('_topic') and key not in camera_params:old[key]=base+'unified/'+key
configs=[('partial_passage_assessment',str(perception/'lib/racing_perception_cpp/partial_passage_assessment'),profile),
    ('square_gate_detector',str(perception/'lib/racing_perception_cpp/square_gate_detector'),old)]
cfg=args.shadow_profile or Path(__file__).resolve().parents[1]/'config/unified_passage_shadow_recorded_20260905.yaml'
unified=yaml.safe_load(cfg.read_text())['unified_passage_shadow']['ros__parameters']
unified.update(json.loads((root/'recorded_openvins_parameters.json').read_text()))
unified.update(enabled=True,use_sim_time=True)
configs.append(('unified_passage_shadow',str(planning),unified))
unified_remaps=[]
for source,destination in {
 '/ov_msckf/odomimu':base+'odom','/perception/gates/detections':old['detection_array_topic'],
 '/perception/gates/partial_passage_assessment':base+'assessment',
 '/offboard_mission/target_epoch':base+'epoch','/offboard_mission/state':base+'state',
 '/offboard_mission/expected_gate_shape':base+'shape',
 '/planning/shadow/unified_passage_result':base+'unified_plan'}.items():unified_remaps+=['-r',source+':='+destination]
input_topics={
    '/camera/realsense2_camera/depth/image_rect_raw/compressedDepth':'depth',
    '/camera/realsense2_camera/depth/camera_info':'info','/ov_msckf/odomimu':'odom',
    '/offboard_mission/target_epoch':'epoch','/offboard_mission/state':'state',
    '/offboard_mission/expected_gate_shape':'shape'}
assert 0<=args.begin_offset_s<args.end_offset_s
begin=dataset.t0+round(args.begin_offset_s*1e9); end=dataset.t0+round(args.end_offset_s*1e9)
events=[];preload=[]
for name in input_topics:
    records=list(dataset.raw(name)); earlier=[r for r in records if r[0]<begin]
    if earlier and input_topics[name]!='depth':preload.append((earlier[-1][0],name,earlier[-1][1]))
    events.extend((ns,name,raw) for ns,raw in records if begin<=ns<=end)
events.sort(key=lambda r:r[0]); preload.sort(key=lambda r:r[0])
types={name:get_message(dataset.topics[name]['type']) for name in input_topics}
rclpy.init();node=Node('real_passage_replay')
qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE)
pubs={name:node.create_publisher(Image if suffix=='depth' else types[name],base+suffix,qos) for name,suffix in input_topics.items()}
clock=node.create_publisher(Clock,'/clock',qos)
records={k:[] for k in ('assessment','unified_plan','unified_batch','unified_valid','unified_guidance','unified_centered')}
now_ns=begin
def capture(label):
    def callback(message):
        records[label].append(dict(replay_ns=now_ns,message=message_to_ordereddict(message)))
    return callback
subscriptions=[]
for label,cls,topic in [('assessment',PartialPassageAssessment,base+'assessment'),
    ('unified_plan',UnifiedPassageShadow,base+'unified_plan'),('unified_batch',GateDetectionArray,old['detection_array_topic']),
    ('unified_valid',Bool,old['valid_topic']),('unified_guidance',Bool,old['guidance_valid_topic']),
    ('unified_centered',Bool,old['centered_topic'])]:
    q=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if label in ('assessment','unified_plan') else DurabilityPolicy.VOLATILE)
    subscriptions.append(node.create_subscription(cls,topic,capture(label),q))
processes=[];logs=[]
def spin(duration):
    stop=time.monotonic()+duration
    while time.monotonic()<stop:rclpy.spin_once(node,timeout_sec=min(.003,max(0,stop-time.monotonic())))
def set_clock(ns):
    global now_ns
    now_ns=ns;m=Clock();m.clock.sec,m.clock.nanosec=divmod(ns,10**9);clock.publish(m)
def publish(event):
    ns,name,raw=event;message=deserialize_message(raw,types[name])
    if input_topics[name]=='depth':
        payload=bytes(message.data);position=payload.find(b'\x89PNG\r\n\x1a\n')
        assert position>=0
        image=cv2.imdecode(np.frombuffer(payload[position:],np.uint8),cv2.IMREAD_UNCHANGED)
        assert image.shape==(480,848) and image.dtype==np.uint16
        decoded=Image();decoded.header=message.header;decoded.height,decoded.width=image.shape
        decoded.encoding='16UC1';decoded.step=image.shape[1]*2
        decoded.data=array.array('B',image.astype('<u2',copy=False).tobytes())
        message=decoded
    pubs[name].publish(message)
try:
    for name,binary,params in configs:
        p=outroot/(name+'_replay.yaml');p.write_text(yaml.safe_dump({name:{'ros__parameters':params}}))
        log=(outroot/(name+'_replay.log')).open('w');logs.append(log)
        args=[binary,'--ros-args','--params-file',str(p)]
        if name=='unified_passage_shadow':args+=unified_remaps
        processes.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT))
    deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        if all(p.poll() is None for p in processes) and node.count_subscribers(base+'depth')==2 and node.count_subscribers(base+'epoch')==3 and records['unified_plan']:break
        spin(.01)
    else:raise RuntimeError('node discovery failed; inspect replay logs')
    set_clock(begin);spin(.1)
    for event in preload:publish(event);spin(.03)
    wall_start=time.monotonic();schedule_start=wall_start;last_progress=0;late=[];slip=0.
    for event in events:
        ns=event[0];target=schedule_start+(ns-begin)/1e9/rate
        if target>time.monotonic():spin(target-time.monotonic())
        lateness=max(0,time.monotonic()-target);late.append(lateness)
        # A host pause must not become a burst through the detector's steady
        # rate limiter. Shift only wall scheduling; source stamps/order stay exact.
        if lateness>.01:schedule_start+=lateness;slip+=lateness
        set_clock(ns);publish(event)
        rclpy.spin_once(node,timeout_sec=0)
        if ns-last_progress>20_000_000_000:
            print('replayed t=',round((ns-dataset.t0)/1e9,2),flush=True);last_progress=ns
        if any(p.poll() is not None for p in processes):raise RuntimeError('child exited')
    spin(.3)
    for key,value in records.items():(outroot/(key+'_replay.json')).write_text(json.dumps(value))
    summary=dict(sensor_events=len(events),depth_published=sum(input_topics[e[1]]=='depth' for e in events),
        actual_wall_duration_s=time.monotonic()-wall_start,maximum_schedule_lateness_s=max(late),wall_schedule_slip_s=slip,
        output_counts={k:len(v) for k,v in records.items()},rate=rate,
        mode='recorded bag arrival order and source stamps, localhost domain183; slowed replay does not establish realtime performance')
    (outroot/'replay_transport.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary),flush=True)
    assert node.count_publishers('/fmu/in/trajectory_setpoint')==0
finally:
    for process in processes:
        process.terminate()
        try:process.wait(timeout=5)
        except subprocess.TimeoutExpired:process.kill();process.wait()
    for log in logs:log.close()
    node.destroy_node();rclpy.shutdown()
