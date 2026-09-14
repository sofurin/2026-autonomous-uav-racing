#!/usr/bin/env python3
"""Run with ROS2 Python: read a bag database and stream source-paired PNG/JPEG tar.
No camera access or writes to the bag. stdout is binary tar; diagnostics are stderr.
"""
import argparse
import bisect
import io
import json
import sqlite3
import sys
import tarfile
from pathlib import Path
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("database", type=Path)
parser.add_argument("--start", type=float, default=89.5)
parser.add_argument("--duration", type=float, default=10.0)
args = parser.parse_args()
if args.start < 0 or args.duration <= 0:
    parser.error("expected nonnegative start and positive duration")
db = sqlite3.connect(args.database.resolve().as_uri()+"?mode=ro", uri=True)
topics = dict(db.execute("select name,id from topics"))
base = db.execute("select min(timestamp) from messages").fetchone()[0]
start = base + round(args.start*1e9)
end = start + round(args.duration*1e9)

def read(topic, lo, hi):
    for receipt, raw in db.execute(
            "select timestamp,data from messages where topic_id=? and timestamp>=? and timestamp<? order by timestamp",
            (topics[topic],lo,hi)):
        msg = deserialize_message(raw,CompressedImage)
        yield (msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec,
               receipt,bytes(msg.data),msg.format,msg.header.frame_id)

infra = list(read("/camera/realsense2_camera/infra1/image_rect_raw/compressed",start,end))
depth = sorted(read("/camera/realsense2_camera/depth/image_rect_raw/compressedDepth",
                    start-200_000_000,end+200_000_000),key=lambda x:x[0])
if not infra or not depth:
    raise ValueError("empty image window")
stamps = [d[0] for d in depth]
pairs = []
with tarfile.open(fileobj=sys.stdout.buffer,mode="w|") as out:
    def emit(name, data):
        info = tarfile.TarInfo(name)
        info.size = len(data)
        info.mode = 0o644
        out.addfile(info,io.BytesIO(data))
    for i, ir in enumerate(infra):
        index = bisect.bisect_left(stamps,ir[0])
        candidates = depth[max(0,index-1):min(len(depth),index+1)]
        dep = min(candidates,key=lambda x:abs(x[0]-ir[0]))
        if abs(dep[0]-ir[0]) >= 1_000_000:
            raise ValueError("no source-paired depth within 1 ms")
        if not ir[2].startswith(b"\xff\xd8") or not dep[2][12:].startswith(b"\x89PNG\r\n\x1a\n"):
            raise ValueError("unexpected compressed image framing")
        if "16UC1" not in dep[3] or "compressedDepth" not in dep[3]:
            raise ValueError("depth must be uint16 millimetre compressedDepth")
        ir_name,dep_name = f"ir_{i}.jpg",f"depth_{i}.png"
        emit(ir_name,ir[2]);emit(dep_name,dep[2][12:])
        pairs.append(dict(id=i,ir=ir_name,depth=dep_name,ir_source_ns=ir[0],
                          depth_source_ns=dep[0],ir_receipt_ns=ir[1],depth_receipt_ns=dep[1],
                          ir_frame_id=ir[4],depth_frame_id=dep[4]))
    emit("pairs.json",json.dumps(dict(pairs=pairs,pixel_registration_verified=False,
        registration_reason="recording contains no IR CameraInfo",
        bag=args.database.name,start_receipt_relative_s=args.start,duration_s=args.duration),indent=2).encode())
print(f"extracted {len(pairs)} source pairs",file=sys.stderr)
