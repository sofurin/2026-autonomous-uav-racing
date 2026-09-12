"""Image-time aperture conservatism audit; no online geometry or flight authority.

Consumes old-schema decoded shadows and source-attitude snapshots produced by
racing_px4_control/test/audit_aperture_inputs.py. Only unmerged complete rectangles
have recoverable opening/body provenance here. Excludes merged regions and circles.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from body_envelope import projected_intervals


def stats(values):
    return dict(minimum=float(min(values)), median=float(np.median(values)), maximum=float(max(values)))


def audit(shadow_path, snapshot_path, body_size, measured_size, body_offset):
    shadows=json.loads(shadow_path.read_text())
    snapshots=json.loads(snapshot_path.read_text())
    messages={}
    for receipt,m in shadows:
        key=(receipt,m['target_epoch'],m['source_frame_index'])
        if key in messages:raise ValueError('duplicate message identity')
        messages[key]=m
    rows=[];skips=Counter()
    for source in snapshots['frames']:
        if (source['shape'],source['mask'])!=(1,1):
            skips[f"shape_{source['shape']}_mask_{source['mask']}"]+=1;continue
        m=messages[(source['receipt_s'],source['epoch'],source['frame'])]
        gates=[g for g in m['planned_gates'] if g['complete_frame'] and (g['shape'],g['source_mask'])==(1,1)]
        if len(gates)!=1:raise ValueError('unique complete source rectangle required')
        g=gates[0];a=m['source_assessment'];snapshot=source.get('frame_snapshot')
        if snapshot is None:skips['missing_source_attitude']+=1;continue
        center=np.array([g['plane_pose']['position'][k] for k in 'xyz'])
        if len(snapshot)!=25 or np.linalg.norm(center-np.array(snapshot[16:19]))>1e-8:
            raise ValueError('source geometry mismatch')
        quaternions=[np.array(snapshot[4:8]),np.array([g['plane_pose']['orientation'][k] for k in 'xyzw'])]
        if any(not np.all(np.isfinite(q)) or abs(np.linalg.norm(q)-1)>1e-6 for q in quaternions):
            raise ValueError('source unit attitudes required')
        body_rotation,gate_rotation=[Rotation.from_quat(q).as_matrix() for q in quaternions]
        relative=gate_rotation.T@body_rotation
        opening=np.array([a['assumed_opening_width_m'],a['assumed_opening_height_m']])
        old=np.array([a['assumed_plane_body_width_m'],a['assumed_plane_body_height_m']])
        tracking=float(a['assumed_tracking_error_m']);safety=float(a['assumed_safety_margin_m'])
        error=float(g['center_error_m'])
        if (not np.all(np.isfinite(np.r_[opening,old,tracking,safety,error])) or
            np.any(opening<=0) or np.any(old<=0) or min(tracking,safety,error)<0):
            raise ValueError('finite positive profile and known position bound required')
        polygon=(np.array([[v[k] for k in 'xyz'] for v in g['nominal_region']])-center)@gate_rotation
        expected=opening-old-2*(tracking+safety)
        if len(polygon)!=4 or np.max(abs(polygon[:,2]))>1e-6 or not np.allclose(np.ptp(polygon[:,:2],axis=0),expected,atol=1e-7,rtol=0):
            raise ValueError('unmerged profile erosion does not reproduce nominal polygon')
        if abs(error-source['center_error_m'])>1e-10:raise ValueError('position budget mismatch')
        variants={}
        for name,size,degrees in [('fixed_plane',None,None),('confirmed_snapshot',body_size,0),
                                  ('confirmed_rotation_ball_5deg',body_size,5),('measured_snapshot',measured_size,0)]:
            if size is None:low,high=-old/2,old/2
            else:
                low,high=projected_intervals(size,relative,body_offset,np.deg2rad(degrees))
                low,high=low[:2],high[:2]
            # Positive widths mean that SOME body-reference crossing point exists;
            # the recorded trajectory/target is not asserted to use that point.
            width=high-low
            free=(opening-width)/2
            result=dict(projected_width_m=float(width[0]),projected_height_m=float(width[1]),
                        geometric_region_inradius_m=float(min(free)),tracking_scenarios={})
            for required in (.02,.08,.16):
                # Never discard a larger embedded tracking reserve.
                edge=safety+max(tracking,required)+error
                needed=width+2*edge
                result['tracking_scenarios'][str(required)]=dict(
                    position_region_margin_m=float(min(free)-edge),
                    minimum_opening_width_m=float(needed[0]),minimum_opening_height_m=float(needed[1]))
            variants[name]=result
        rows.append(dict(epoch=source['epoch'],frame=source['frame'],receipt_s=source['receipt_s'],
                         angular_bounds_known=min(g['normal_error_rad'],g['in_plane_error_rad'])>=0,
                         opening_assumption_m=opening.tolist(),center_error_m=error,variants=variants))
    if not rows:raise ValueError('no supported source rectangles')
    summary={}
    for name in rows[0]['variants']:
        values=[r['variants'][name] for r in rows]
        summary[name]=dict(projected_height_m=stats([v['projected_height_m'] for v in values]),
            geometric_region_positive=sum(v['geometric_region_inradius_m']>0 for v in values),
            tracking_scenarios={str(t):dict(position_region_positive=sum(v['tracking_scenarios'][str(t)]['position_region_margin_m']>1e-9 for v in values),
                minimum_opening_height_m=stats([v['tracking_scenarios'][str(t)]['minimum_opening_height_m'] for v in values])) for t in (.02,.08,.16)})
    return dict(analyzed_source_publications=len(rows),skipped=dict(skips),
        angular_bounds_known=sum(r['angular_bounds_known'] for r in rows),
        confirmed_body_size_m=body_size,measured_body_size_m=measured_size,body_center_offset_assumption_m=body_offset,
        input_sha256={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in [shadow_path,snapshot_path]},
        summary=summary,rows=rows,path_clearance_checked=False,crossing_authorized=False,
        scope='Source-time VIO IMU/body axes and approximate coincident origin, assumed opening only. No future attitude, target/path admission or angular-error clearance. Publications are not independent physical trials.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('shadows',type=Path);parser.add_argument('snapshots',type=Path)
    parser.add_argument('--body-size',nargs=3,type=float,required=True)
    parser.add_argument('--measured-size',nargs=3,type=float,required=True)
    parser.add_argument('--body-offset',nargs=3,type=float,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();result=audit(args.shadows,args.snapshots,args.body_size,args.measured_size,args.body_offset)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='rows'},indent=2))
