"""Validate grid evidence and launch IR diagnostics or opt-in next-gate supplementation."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import sys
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
    p.add_argument('--planner-candidates',action='store_true',help='Enable measured-circle supplements for next-gate preview')
    p.add_argument('--join-binary',type=Path)
    p.add_argument('--baseline-topic',default='/perception/gates/detections')
    p.add_argument('--preview-topic',default='/perception/gates/preview_detections')
    p.add_argument('--nominal-circle-opening-radius-m',type=float,default=.5)
    a=p.parse_args();params=prepare_parameters(a.grid_evidence,a.mode,a.sdk_binary)
    if a.planner_candidates:
        if not a.join_binary or not a.join_binary.is_file():p.error('--planner-candidates requires --join-binary')
        if a.baseline_topic==a.preview_topic:p.error('preview output must differ from baseline input')
        params.update(publish_planner_candidates=True,nominal_circle_opening_radius_m=a.nominal_circle_opening_radius_m)
    with tempfile.TemporaryDirectory(prefix='ir-preview-launch-') as temp:
        path=Path(temp)/'params.yaml';path.write_text(yaml.safe_dump({'ir_supplemental_preview':{'ros__parameters':params}}))
        cmd=[str(a.binary),'--ros-args','--params-file',str(path),'-r','ir:='+a.ir_topic,
             '-r','depth:='+a.depth_topic,'-r','depth_info:='+a.depth_info_topic,
             '-r','target_epoch:=/offboard_mission/target_epoch','-r','reset_counters:=/offboard_mission/reset_counters']
        join=None;producer=None
        try:
            if a.planner_candidates:
                join=subprocess.Popen([str(a.join_binary),'--ros-args','-p','use_sim_time:='+str(a.mode=='recorded_replay').lower(),
                    '-r','baseline:='+a.baseline_topic,'-r','supplemental:=/ir_supplemental_preview/candidates',
                    '-r','preview_detections:='+a.preview_topic,'-r','target_epoch:=/offboard_mission/target_epoch',
                    '-r','reset_counters:=/offboard_mission/reset_counters'])
            if join is None:raise SystemExit(subprocess.run(cmd).returncode)
            producer=subprocess.Popen(cmd)
            while producer.poll() is None and join.poll() is None:time.sleep(.1)
            if join.poll() is not None:raise RuntimeError('preview join exited; stop using the supplemented topic')
            print('IR producer exited; preview join continues with baseline detections only.',file=sys.stderr)
            raise SystemExit(join.wait())
        finally:
            if producer is not None and producer.poll() is None:
                producer.terminate()
                try:producer.wait(timeout=5)
                except subprocess.TimeoutExpired:producer.kill();producer.wait()
            if join is not None:
                join.terminate()
                try:join.wait(timeout=5)
                except subprocess.TimeoutExpired:join.kill();join.wait()
if __name__=='__main__':main()
