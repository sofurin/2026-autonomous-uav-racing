#!/usr/bin/env python3
"""Normalize a captured rs-enumerate-devices -c report plus bag ROS metadata.
The output retains hashes and does not by itself declare validation success.
"""
import argparse
import hashlib
import json
import re
from pathlib import Path

def build_grid_evidence(sdk_report,rosout,camera_metadata):
    text=sdk_report.read_text()
    logs=json.loads(rosout.read_text())
    info=json.loads(camera_metadata.read_text())["/camera/realsense2_camera/depth/camera_info"]
    serials=re.findall(r"^\s*Serial Number\s*:\s*(\S+)",text,re.M)
    if len(serials)!=1:raise ValueError("expected exactly one device")
    recorded_serials={m["message"].split(":",1)[1].strip() for m in logs
                      if m["name"]=="camera.realsense2_camera" and m["message"].startswith("Device Serial No:")}
    if len(recorded_serials)!=1:raise ValueError("expected one recorded device serial")
    def intrinsic(stream,fmt):
        pattern=r'Intrinsic of "'+re.escape(stream)+r'" / '+str(info['width'])+'x'+str(info['height'])+r' / \{'+fmt+r'\}\s*(.*?)(?=\n\s*Intrinsic|\nExtrinsic|\Z)'
        matches=re.findall(pattern,text,re.S)
        if len(matches)!=1:raise ValueError("missing or ambiguous SDK intrinsic")
        fields=dict(re.findall(r'^\s*(Width|Height|PPX|PPY|Fx|Fy|Distortion|Coeffs):\s*([^\n]+)',matches[0],re.M))
        return dict(width=int(fields['Width']),height=int(fields['Height']),format=fmt,
            intrinsics=[float(fields[k]) for k in ['Fx','Fy','PPX','PPY']],
            distortion_model=fields['Distortion'].strip(),coeffs=[float(v) for v in fields['Coeffs'].split()])
    pattern=r'Extrinsic from "Depth"\s+To\s+"Infrared 1"\s*:\s*Rotation Matrix:\s*(.*?)Translation Vector:\s*([^\n]+)'
    matches=re.findall(pattern,text,re.S)
    if len(matches)!=1:raise ValueError("missing or ambiguous depth/IR1 extrinsic")
    rotation,translation=matches[0]
    profiles={}
    for m in logs:
        if m['name']!='camera.realsense2_camera':continue
        match=re.fullmatch(r'Open profile: stream_type: (Infra\(1\)|Depth\(0\)), Format: (\w+), Width: (\d+), Height: (\d+), FPS: (\d+)',m['message'])
        if not match:continue
        stream,fmt,w,h,fps=match.groups()
        key='depth_profile' if stream=='Depth(0)' else 'ir1_profile'
        profile=dict(width=int(w),height=int(h),format=fmt,fps=int(fps))
        if key in profiles and profiles[key]!=profile:raise ValueError('recorded profile changed')
        profiles[key]=profile
    k=info['k']
    recorded_info=dict(width=info['width'],height=info['height'],frame_id=info['header']['frame_id'],
        intrinsics=[k[0],k[4],k[2],k[5]],distortion_model=info['distortion_model'],
        coeffs=info['d'],rectification=info['r'],projection=info['p'])
    hash_file=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
    evidence=dict(current=dict(serial=serials[0],depth=intrinsic('Depth','Z16'),ir1=intrinsic('Infrared 1','Y8'),
        depth_to_ir1=dict(rotation=[float(v) for v in rotation.split()],translation=[float(v) for v in translation.split()])),
        recorded=dict(serial=next(iter(recorded_serials)),depth_camera_info=recorded_info,**profiles),
        provenance=dict(current_sdk_sha256=hash_file(sdk_report),recorded_rosout_sha256=hash_file(rosout),recorded_camera_info_sha256=hash_file(camera_metadata)))
    return evidence

if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("sdk_report",type=Path);p.add_argument("rosout",type=Path)
    p.add_argument("camera_metadata",type=Path);p.add_argument("output",type=Path)
    a=p.parse_args()
    a.output.write_text(json.dumps(build_grid_evidence(a.sdk_report,a.rosout,a.camera_metadata),indent=2)+"\n")
