"""Offline input-budget/frame audit. No flight authority or inferred calibration."""
import argparse
import bisect
from collections import Counter
import json
from pathlib import Path
import numpy as np
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation, Slerp


def xyz(p): return np.array([p[k] for k in 'xyz'],dtype=float)
def stamp(m): return m['header']['stamp']['sec']+m['header']['stamp']['nanosec']*1e-9
def stamp_key(m): return (m['header']['stamp']['sec'],m['header']['stamp']['nanosec'])
def rot(q): return Rotation.from_quat([q[k] for k in 'xyzw']).as_matrix()
def statistics(v):
    return dict(count=len(v),minimum=float(min(v)),median=float(np.median(v)),maximum=float(max(v))) if len(v) else dict(count=0)

def tracking_topup(required,embedded):
    if not np.isfinite([required,embedded]).all() or min(required,embedded)<0:raise ValueError('unknown tracking budget')
    return max(0.,required-embedded)

def polygon_inradius(p):
    p=np.asarray(p,dtype=float)
    if p.ndim!=2 or p.shape[1]!=2 or not 3<=len(p)<=32 or not np.isfinite(p).all():raise ValueError('invalid polygon')
    edges=np.roll(p,-1,axis=0)-p;length=np.linalg.norm(edges,axis=1)
    if min(length)<1e-9:raise ValueError('degenerate edge')
    area=np.sum(p[:,0]*np.roll(p[:,1],-1)-p[:,1]*np.roll(p[:,0],-1))
    if abs(area)<1e-9:raise ValueError('degenerate polygon')
    outward=np.sign(area)*np.column_stack([edges[:,1],-edges[:,0]])/length[:,None]
    limits=np.sum(outward*p,axis=1)
    if np.max(outward@p.T-limits[:,None])>1e-7:raise ValueError('nonconvex polygon')
    result=linprog([0.,0.,-1.],A_ub=np.column_stack([outward,np.ones(len(p))]),b_ub=limits,
                   bounds=[(None,None),(None,None),(0,None)],method='highs')
    if not result.success:raise ValueError('inradius optimization failed')
    return float(result.x[2])

def physical_optical_transform(local_from_frd,local_position,imu_from_camera,imu_camera_translation):
    # Same FLU/FRD body-axis convention as odom_bridge, conditional on IMU origin alignment.
    local_from_imu=local_from_frd@np.diag([1.,-1.,-1.])
    return local_from_imu@imu_from_camera,local_position+local_from_imu@imu_camera_translation

class History:
    def __init__(self,rows,time,position=None,quaternion=None,resets=None):
        self.rows=[m for _,m in rows];self.times=np.array([time(m) for m in self.rows])
        if np.any(np.diff(self.times)<=0):raise ValueError('nonmonotonic sensor history')
        self.position=position;self.quaternion=quaternion;self.resets=resets
    def at(self,t):
        i=bisect.bisect_left(self.times,t,lo=1)
        if i>=len(self.times) or t<self.times[0] or self.times[i]-self.times[i-1]>.06:raise ValueError('missing source-time bracket')
        a,b=self.rows[i-1],self.rows[i]
        if self.resets and self.resets(a)!=self.resets(b):raise ValueError('reset crossed by bracket')
        u=(t-self.times[i-1])/(self.times[i]-self.times[i-1])
        position=(1-u)*self.position(a)+u*self.position(b) if self.position else None
        rotation=Slerp([0.,1.],Rotation.from_quat([self.quaternion(a),self.quaternion(b)]))(u).as_matrix() if self.quaternion else None
        return position,rotation,a,b,u

def audit(root,profile,tracking):
    telemetry=json.loads((root/'telemetry.json').read_text());shadow=json.loads((root/'shadow_candidates.json').read_text())
    import yaml
    params=next(iter(yaml.safe_load(profile.read_text()).values()))['ros__parameters']
    prefix='openvins.imu_from_camera_depth_optical.'
    camera_t=np.array([params[prefix+'translation.'+k] for k in 'xyz'])
    camera_r=Rotation.from_quat([params[prefix+'rotation.'+k] for k in 'xyzw']).as_matrix()
    offset=params['openvins.camera_to_imu_offset_s']
    transform_translation=params['openvins.transform_translation_uncertainty_m'];transform_rotation=params['openvins.transform_rotation_uncertainty_rad']
    vio=History(telemetry['/ov_msckf/odomimu'],stamp,lambda m:xyz(m['pose']['pose']['position']),lambda m:[m['pose']['pose']['orientation'][k] for k in 'xyzw'])
    local=History(telemetry['/fmu/out/vehicle_local_position_v1'],lambda m:m['timestamp_sample']*1e-6,
                  lambda m:xyz(m),resets=lambda m:tuple(m[k] for k in ['xy_reset_counter','z_reset_counter','heading_reset_counter']))
    attitude=History(telemetry['/fmu/out/vehicle_attitude'],lambda m:m['timestamp_sample']*1e-6,
                     quaternion=lambda m:m['q'][1:]+m['q'][:1],resets=lambda m:m['quat_reset_counter'])
    raw={stamp_key(m):m for _,m in telemetry['/perception/gates/detections']}
    rows=[];skips=Counter()
    for receipt,message in shadow:
        for gate in message['planned_gates']:
            if not gate['complete_frame']:continue
            assessment=message['source_assessment'];center=xyz(gate['plane_pose']['position']);rotation=rot(gate['plane_pose']['orientation'])
            polygon=(np.array([xyz(p) for p in gate['nominal_region']])-center)@rotation
            if np.max(abs(polygon[:,2]))>1e-6:raise ValueError('nonplanar recorded region')
            radius=polygon_inradius(polygon[:,:2]);error=gate['center_error_m'];embedded=assessment['assumed_tracking_error_m']
            row=dict(epoch=message['target_epoch'],frame=message['source_frame_index'],receipt_s=receipt,
                shape=gate['shape'],mask=gate['source_mask'],inradius_m=radius,center_error_m=error,
                normal_error_rad=gate['normal_error_rad'],in_plane_error_rad=gate['in_plane_error_rad'],
                recorded_error_region_nonempty=gate['error_region_nonempty'],
                positional_nonempty=radius>error+1e-9,
                embedded_tracking_m=embedded,required_tracking_m=tracking,
                current_positional_margin_m=radius-error-tracking,
                tracking_once_positional_margin_m=radius-error-tracking_topup(tracking,embedded))
            # evaluate_position_budget publishes a positional diagnostic only.
            if row['positional_nonempty']!=gate['error_region_nonempty']:raise ValueError('producer positional diagnostic does not reproduce')
            source=stamp(message)+offset
            try:
                vp,vr,_,_,_=vio.at(source);lp,_,la,lb,u=local.at(source);_,ar,_,_,_=attitude.at(source)
                yaw=la['heading']+u*np.arctan2(np.sin(lb['heading']-la['heading']),np.cos(lb['heading']-la['heading']))
                optical=(vr@camera_r).T@(center-vp-vr@camera_t)
                legacy_r=np.array([[-np.sin(yaw),0,np.cos(yaw)],[np.cos(yaw),0,np.sin(yaw)],[0,1,0]])
                physical_r,physical_t=physical_optical_transform(ar,lp,camera_r,camera_t)
                legacy=lp+legacy_r@optical;physical=physical_t+physical_r@optical
                delta=physical-legacy
                row.update(frame_difference_m=float(np.linalg.norm(delta)),frame_vertical_difference_m=float(delta[2]),
                           physical_center_local_m=physical.tolist(),legacy_center_local_m=legacy.tolist(),
                           body_tilt_deg=float(np.rad2deg(np.arccos(np.clip(ar[2,2],-1,1)))),
                           frame_snapshot=[source,*vp,*Rotation.from_matrix(vr).as_quat(),*lp,yaw,*Rotation.from_matrix(ar).as_quat(),*center,*physical,*legacy])
                # Reproduce the full-source scalar error from the exact image before drawing conclusions about parameters.
                detections=raw.get(stamp_key(message),{}).get('detections',[])
                matches=[d for d in detections if d['shape']==gate['shape'] and not d['is_partial'] and np.linalg.norm(xyz(d['pose']['position'])-optical)<.10]
                if len(matches)==1 and gate['source_mask']==1:
                    d=matches[0];name='rectangle' if gate['shape']==1 else 'circle'
                    base=params['adapter.'+name+'.center_uncertainty_m'];rms=d['plane_rms_m'];range_term=np.linalg.norm(xyz(d['pose']['position']))*transform_rotation
                    row['source_error_ledger']=dict(detector_base_m=base,plane_rms_m=rms,transform_translation_m=transform_translation,
                         range_rotation_m=float(range_term),residual_m=float(error-base-rms-transform_translation-range_term))
            except ValueError as e:skips[str(e)]+=1
            rows.append(row)
    def summarize(selected):
        return dict(count=len(selected),recorded_position_nonempty=sum(r['recorded_error_region_nonempty'] for r in selected),
            angular_bounds_known=sum(min(r['normal_error_rad'],r['in_plane_error_rad'])>=0 for r in selected),
            positional_nonempty_with_tracking_once=sum(r['tracking_once_positional_margin_m']>0 for r in selected),
            inradius_m=statistics([r['inradius_m'] for r in selected]),center_error_m=statistics([r['center_error_m'] for r in selected]),
            frame_difference_m=statistics([r['frame_difference_m'] for r in selected if 'frame_difference_m' in r]),
            frame_vertical_difference_m=statistics([r['frame_vertical_difference_m'] for r in selected if 'frame_vertical_difference_m' in r]))
    return dict(summary=summarize(rows),by_epoch={str(e):summarize([r for r in rows if r['epoch']==e]) for e in sorted({r['epoch'] for r in rows})},
        by_source={f'{s}_{m}':summarize([r for r in rows if (r['shape'],r['mask'])==(s,m)]) for s,m in sorted({(r['shape'],r['mask']) for r in rows})},
        source_error_residual_m=statistics([r['source_error_ledger']['residual_m'] for r in rows if 'source_error_ledger' in r]),
        frame_skips=dict(skips),profile=str(profile),execution_tracking_scenario_m=tracking,
        scope='Recorded-input audit; full-attitude comparison assumes existing FLU/FRD convention and co-located IMU origins. No surveyed gate ground truth or flight authorization.',frames=rows)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('root',type=Path);parser.add_argument('profile',type=Path)
    parser.add_argument('--tracking',type=float,required=True);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--frame-fixture',type=Path)
    args=parser.parse_args();report=audit(args.root,args.profile,args.tracking);args.output.write_text(json.dumps(report,indent=2)+'\n')
    if args.frame_fixture:
        args.frame_fixture.write_text(''.join(' '.join(format(float(x),'.17g') for x in r['frame_snapshot'])+'\n' for r in report['frames'] if 'frame_snapshot' in r))
    print(json.dumps({k:v for k,v in report.items() if k!='frames'},indent=2))
