"""Find causal historical-depth coverage gaps for recorded recovery previews."""
import argparse
import bisect
from collections import Counter
import csv
import json
from pathlib import Path
import struct
import numpy as np

from recovery_space_witness import (
    DepthScope, DepthEvent, audit_witnesses, quaternion_matrix, swept_box_witnesses)


def ns(stamp):
    return stamp['sec']*1000000000+stamp['nanosec']


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('audit_root',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--prefix',type=Path,help='Additional raw prefix with metadata.json and PNGs')
    parser.add_argument('--poses',type=Path,help='Exact-event pose CSV including the prefix')
    args=parser.parse_args()
    root=args.audit_root;out=args.output
    out.mkdir(parents=True,exist_ok=True)
    prior=root/'frame_recovery_preview_rc_latest'
    candidate_rows=list(csv.DictReader((prior/'candidates.csv').open()))
    selected={int(r['index']):r for r in candidate_rows if r['preferred']=='camera_back'}
    if not selected:
        raise ValueError('No recorded backward projection candidates')
    diagnostics={ns(d['source_stamp']):d for d in
                 map(json.loads,(prior/'input_diagnostics.jsonl').read_text().splitlines())}
    pose_rows=list(csv.DictReader((args.poses or root/'recovery_space_event_poses.csv').open()))
    calib_lines=(root/'boundary_tracking_calibration.txt').read_text().splitlines()
    calibration=list(map(float,calib_lines[0].split()))
    if len(calibration)!=11:
        raise ValueError('Invalid captured calibration layout')
    offset,maximum_gap=calibration[:2]
    imu_from_camera_t=np.array(calibration[4:7])
    imu_from_camera_r=quaternion_matrix(calibration[7:11])
    calibration_id=calib_lines[1]
    camera_info=json.loads((root/'second_gate_audit/rc_latest/camera.json').read_text())
    k=camera_info['k']
    case=json.loads((root/'boundary_event_poses.json').read_text(encoding='utf-8-sig'))['rc_latest']
    prefix=json.loads((args.prefix/'metadata.json').read_text()) if args.prefix else None
    odometry_by_source={row['source_ns']:row for row in case['odometry']}
    prefix_indices=set()
    if prefix:
        if prefix['bag']!=case['bag']:
            raise ValueError('Prefix comes from a different bag')
        if not prefix['camera_info'] or any(
                info['k']!=k or info['width']!=camera_info['width'] or info['height']!=camera_info['height']
                for info in prefix['camera_info']):
            raise ValueError('Prefix camera calibration is missing or changed')
        prefix_indices={row['index'] for row in prefix['frames']}
        for row in prefix['odometry']:
            if row['source_ns'] in odometry_by_source and row!=odometry_by_source[row['source_ns']]:
                raise ValueError('Conflicting odometry at the same source time')
            odometry_by_source[row['source_ns']]=row
    odom=sorted(odometry_by_source.values(),key=lambda row:row['source_ns'])
    odom_stamps=[row['source_ns'] for row in odom]
    first_d=diagnostics[int(next(iter(selected.values()))['source_ns'])]
    scope=DepthScope(first_d['source_instance'],first_d['world_epoch'],first_d['world_frame'],
                     first_d['header']['frame_id'],calibration_id)
    metadata_by_index={row['index']:row for row in case['frames']}
    if prefix:
        if prefix_indices.intersection(metadata_by_index):
            raise ValueError('Prefix fixture indices overlap existing frames')
        metadata_by_index.update({row['index']:row for row in prefix['frames']})
        if any(info['frame']!=scope.camera_frame for info in prefix['camera_info']):
            raise ValueError('Prefix camera-info frame changed')
    history=[];by_index={};imu_centers={};imu_rotations={};maximum_imu_error=0.
    for row in pose_rows:
        index=int(row['index']);source=int(row['source_ns'])
        metadata=metadata_by_index[index]
        if (metadata['source_ns']!=source or metadata['frame']!=scope.camera_frame or
                int(row['available_ns'])<metadata['received_ns'] or index in by_index):
            raise ValueError('Pose export does not match its original depth event')
        d=diagnostics.get(source)
        if d is not None and (d['source_instance']!=scope.source_instance or d['world_epoch']!=scope.world_epoch or
                d['calibration_id']!=calibration_id or d['world_frame']!=scope.world_frame or
                d['header']['frame_id']!=scope.camera_frame):
            raise ValueError('Recorded depth scope changed')
        path=root/'second_gate_audit'/'rc_latest'/f'{index}.bin'
        if index in prefix_indices:
            path=args.prefix/f'{index}.bin'
        if path.exists():
            with path.open('rb') as handle:
                height,width,fx,fy,cx,cy=struct.unpack('<IIdddd',handle.read(40))
            if not 32<=height<=1080 or not 32<=width<=1920 or path.stat().st_size!=40+2*height*width:
                raise ValueError('Invalid depth fixture dimensions or length')
            depth=np.memmap(path,mode='r',dtype='<u2',offset=40,shape=(height,width))
        else:
            # Earlier raw depth PNGs are present in the original export even
            # though the later detector comparison omitted their .bin files.
            import cv2
            depth=cv2.imread(str(path.with_suffix('.png')),cv2.IMREAD_UNCHANGED)
            if depth is None or depth.dtype!=np.uint16 or depth.shape!=(camera_info['height'],camera_info['width']):
                raise ValueError('Invalid earlier raw depth PNG')
            fx,fy,cx,cy=k[0],k[4],k[2],k[5]
        if (fx,fy,cx,cy)!=(k[0],k[4],k[2],k[5]):
            raise ValueError('Captured camera intrinsics changed')
        rotation=quaternion_matrix([float(row[k]) for k in ('qx','qy','qz','qw')])
        position=np.array([float(row[k]) for k in ('px','py','pz')])
        event=DepthEvent(scope,source,int(row['pose_source_ns']),int(row['available_ns']),
                         position,rotation,(fx,fy,cx,cy),depth)
        history.append(event);by_index[index]=event
        world_from_imu=rotation@imu_from_camera_r.T
        imu=position-world_from_imu@imu_from_camera_t
        imu_centers[index]=imu;imu_rotations[index]=world_from_imu
        # Independent check that the body envelope is centred on the IMU,
        # not accidentally on the offset camera. Integer differences preserve
        # nanoseconds before converting the interpolation fraction to float.
        j=bisect.bisect_left(odom_stamps,source+round(offset*1e9))
        if not 0<j<len(odom):
            raise ValueError('Missing odometry bracket for body-centre cross-check')
        lower,upper=odom[j-1],odom[j]
        gap=(upper['source_ns']-lower['source_ns'])/1e9
        fraction=((source-lower['source_ns'])/1e9+offset)/gap
        if not 0<=fraction<=1 or gap>maximum_gap:
            raise ValueError('Invalid independent interpolation bracket')
        expected=(1-fraction)*np.array(lower['position'])+fraction*np.array(upper['position'])
        error=float(np.linalg.norm(imu-expected))
        maximum_imu_error=max(maximum_imu_error,error)
        if error>1e-7:
            raise ValueError('Camera/IMU transform cross-check failed')

    results=[]
    # Existing experimental 400x400x200 mm body profile, IMU-centred, with
    # 20 mm tracking and 50 mm additional margin on each half extent.
    half=np.array([.2,.2,.1])+.02+.05
    windows=[.5,2.,10.]
    for index,candidate in selected.items():
        current=by_index[index];d=diagnostics[current.source_ns]
        if d['status']!=6 or ns(d['pose_stamp'])!=current.source_ns:
            raise ValueError('Projection candidate lacks its current observed diagnostic')
        displacement=current.world_from_camera@np.array([0.,0.,-.2])
        points=swept_box_witnesses(imu_centers[index],imu_rotations[index],displacement,half)
        body_coordinates=(points-imu_centers[index])@imu_rotations[index]
        distance_from_start=np.linalg.norm(np.maximum(np.abs(body_coordinates)-half,0.),axis=1)
        # Focus the negative conclusion on genuinely newly entered envelope
        # space. A full 5 cm uncertainty ball must lie outside the initial box;
        # the camera's inability to see its own current body is not enough.
        newly_swept=[i for i,distance in enumerate(distance_from_start) if distance>.05]
        for seconds in windows:
            witnesses=audit_witnesses(points,history,scope,source_ns=current.source_ns,
                decision_ns=ns(d['header']['stamp']),history_ns=round(seconds*1e9))
            causal=[event for event in history if
                    current.source_ns-round(seconds*1e9)<=event.source_ns<=current.source_ns and
                    event.available_ns<=ns(d['header']['stamp'])]
            unsupported=[i for i,witness in enumerate(witnesses) if not witness.supported]
            geometric=[i for i,witness in enumerate(witnesses) if witness.geometric_blind]
            new_geometric=[i for i in geometric if i in newly_swept]
            reasons=Counter()
            for i in unsupported:reasons.update(witnesses[i].reasons)
            # Stronger negative evidence: an actual sampled world point whose
            # entire stated uncertainty box is behind every eligible camera.
            rear=[]
            for i in unsupported:
                if causal and all(((points[i]-event.camera_position)@event.world_from_camera)[2]+.05<=0
                                  for event in causal):
                    rear.append(i)
            results.append({'index':index,'source_ns':current.source_ns,'history_s':seconds,
                'causal_images':len(causal),'witnesses':len(points),'supported':len(points)-len(unsupported),
                'oldest_causal_age_s':max((current.source_ns-e.source_ns)/1e9 for e in causal) if causal else None,
                'unsupported':len(unsupported),'entirely_behind_every_causal_camera':len(rear),
                'outside_every_causal_image_frustum':len(geometric),
                'new_volume_witnesses':len(newly_swept),'new_volume_frustum_gaps':len(new_geometric),
                'gap_reason_counts':dict(reasons),'gap_witness_world':points[unsupported[0]].tolist() if unsupported else None,
                'rear_witness_world':points[rear[0]].tolist() if rear else None,
                'frustum_gap_witness_world':points[geometric[0]].tolist() if geometric else None,
                'new_volume_gap_witness_world':points[new_geometric[0]].tolist() if new_geometric else None,
                'new_volume_gap_start_box_distance_m':float(distance_from_start[new_geometric[0]]) if new_geometric else None,
                'space_evidence':'gap_found' if unsupported else 'no_sampled_gap_not_a_volume_proof'})
    summary={
        'selected_projection_candidates':len(selected),'depth_images':len(history),
        'body_dimensions_m':[.4,.4,.2],'tracking_margin_m':.02,'additional_margin_m':.05,
        'combined_position_error_m':.05,'depth_error_m':.02,'valid_depth_m':[.5,3.],
        'witnesses_per_candidate':81,'maximum_imu_center_crosscheck_error_m':maximum_imu_error,
        'windows':{},'flight_authorizations':0,
        'meaning':'Negative coverage witnesses only. Supported rays do not certify a continuous volume, dynamic-scene validity, or a flight trajectory.'}
    for seconds in windows:
        group=[r for r in results if r['history_s']==seconds]
        summary['windows'][str(seconds)]={
            'candidates_with_gaps':sum(r['unsupported']>0 for r in group),
            'candidates_with_definite_rear_blind_witness':sum(r['entirely_behind_every_causal_camera']>0 for r in group),
            'candidates_with_range_independent_frustum_gap':sum(r['outside_every_causal_image_frustum']>0 for r in group),
            'candidates_with_new_volume_frustum_gap':sum(r['new_volume_frustum_gaps']>0 for r in group),
            'minimum_supported_witnesses':min(r['supported'] for r in group),
            'maximum_supported_witnesses':max(r['supported'] for r in group),
            'causal_images_min':min(r['causal_images'] for r in group),
            'causal_images_max':max(r['causal_images'] for r in group),
            'oldest_causal_age_s_min':min(r['oldest_causal_age_s'] for r in group),
            'oldest_causal_age_s_max':max(r['oldest_causal_age_s'] for r in group)}
    (out/'witnesses.json').write_text(json.dumps(results,indent=2)+'\n')
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
