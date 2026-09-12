"""Validate calibration evidence, then launch the diagnostic ROS producer only."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import yaml
from build_grid_evidence import build_grid_evidence
from grid_evidence import validate_grid_evidence
from grid_evidence_io import load_verified_grid_evidence

def prepare_parameters(evidence_path, mode, sdk_binary=None):
    evidence_path=Path(evidence_path)
    evidence=load_verified_grid_evidence(evidence_path)
    if mode=='live':
        executable=sdk_binary or shutil.which('rs-enumerate-devices') or '/opt/ros/humble/bin/rs-enumerate-devices'
        queried=subprocess.run([str(executable),'-c','--no-dds'],capture_output=True,text=True,timeout=15,check=True)
        with tempfile.TemporaryDirectory(prefix='ir-preview-sdk-') as temp:
            sdk=Path(temp)/'sdk.txt';sdk.write_text(queried.stdout)
            root=evidence_path.parent
            current=build_grid_evidence(sdk,root/'recorded_realsense_rosout.json',root/'recorded_camera_metadata.json')
        verdict=validate_grid_evidence(current)
        if not verdict['valid'] or current['current']!=evidence['current']:
            raise ValueError('current device differs from verified recording grid')
    elif mode!='recorded_replay':raise ValueError('unsupported input mode')
    info=evidence['recorded']['depth_camera_info']
    return dict(registration_evidence_sha256=hashlib.sha256(evidence_path.read_bytes()).hexdigest(),
        registration_scope='current_device_at_startup' if mode=='live' else 'recorded_replay',
        expected_width=int(info['width']),expected_height=int(info['height']),expected_intrinsics=[float(v) for v in info['intrinsics']],
        use_sim_time=mode=='recorded_replay')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('binary',type=Path);p.add_argument('grid_evidence',type=Path)
    p.add_argument('--mode',required=True,choices=['live','recorded_replay'])
    p.add_argument('--sdk-binary',type=Path)
    p.add_argument('--ir-topic',default='/camera/realsense2_camera/infra1/image_rect_raw/compressed')
    p.add_argument('--depth-topic',default='/camera/realsense2_camera/depth/image_rect_raw/compressedDepth')
    p.add_argument('--depth-info-topic',default='/camera/realsense2_camera/depth/camera_info')
    a=p.parse_args();params=prepare_parameters(a.grid_evidence,a.mode,a.sdk_binary)
    with tempfile.TemporaryDirectory(prefix='ir-preview-launch-') as temp:
        path=Path(temp)/'params.yaml';path.write_text(yaml.safe_dump({'ir_supplemental_preview':{'ros__parameters':params}}))
        cmd=[str(a.binary),'--ros-args','--params-file',str(path),'-r','ir:='+a.ir_topic,
             '-r','depth:='+a.depth_topic,'-r','depth_info:='+a.depth_info_topic,
             '-r','target_epoch:=/offboard_mission/target_epoch','-r','reset_counters:=/offboard_mission/reset_counters']
        raise SystemExit(subprocess.run(cmd).returncode)
if __name__=='__main__':main()
