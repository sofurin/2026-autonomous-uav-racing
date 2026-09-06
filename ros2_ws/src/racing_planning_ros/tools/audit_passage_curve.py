"""Offline whole-curve plane-contact diagnostic, NEVER swept-body clearance.

Usage: python3 -s audit_passage_curve.py REPLAY_DIRECTORY
Recover each quintic from its 33 published samples, verify all sample residuals,
then solve every gate-plane polynomial over every piece, including tangencies.
This does not model longitudinal vehicle extent, attitude, unobserved obstacles,
or unknown error bounds. It must not set a planner's clearance/flight flags.
"""
import json,sys
from pathlib import Path
from collections import Counter
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import brentq

def xyz(p):return np.array([p[k] for k in 'xyz'],dtype=float)

def unit_interval_roots(coefficients):
    """Partition by derivative roots so even-multiplicity contacts survive.

    Ordinary complex-root filtering can split a flat contact into several roots
    or discard it entirely. This bounded degree-five diagnostic uses stationary
    points and bracketed solves; it is still floating-point, not an interval proof.
    """
    c=np.array(coefficients,dtype=float)
    while len(c)>1 and abs(c[-1])<1e-10:c=c[:-1]
    if len(c)==1:return []
    if len(c)==2:
        root=-c[0]/c[1]
        return [float(np.clip(root,0,1))] if -1e-8<=root<=1+1e-8 else []
    critical=unit_interval_roots(np.polynomial.polynomial.polyder(c))
    boundaries=sorted(set([0.,1.]+critical))
    value=lambda t:float(np.polynomial.polynomial.polyval(t,c))
    tolerance=1e-9*max(1.,float(np.max(abs(c))))
    roots=[t for t in boundaries if abs(value(t))<=tolerance]
    for lo,hi in zip(boundaries,boundaries[1:]):
        a,b=value(lo),value(hi)
        if abs(a)>tolerance and abs(b)>tolerance and a*b<0:
            roots.append(float(brentq(value,lo,hi,xtol=1e-12)))
    return sorted(roots)

def audit_plan(message):
    durations=np.array(message['piece_durations_s'],dtype=float)
    samples=np.array([xyz(p) for p in message['trajectory_samples']])
    if not 1<=len(durations)<=4 or len(samples)!=32*len(durations)+1 or not np.all(np.isfinite(samples)) or not np.all(np.isfinite(durations)) or np.any(durations<=0):
        raise ValueError('invalid bounded piece/sample data')
    u=np.linspace(0.,1.,33);pieces=[];fit_error=0.
    for i in range(len(durations)):
        values=samples[i*32:i*32+33]
        coefficients=np.polynomial.polynomial.polyfit(u,values,5)
        reconstructed=np.polynomial.polynomial.polyval(u,coefficients).T
        fit_error=max(fit_error,float(np.max(np.linalg.norm(reconstructed-values,axis=1))))
        pieces.append(coefficients)
    if fit_error>1e-7:raise ValueError('published points do not reconstruct a quintic')
    reports=[]
    for gate in message['planned_gates']:
        pose=gate['plane_pose'];q=np.array([pose['orientation'][k] for k in 'xyzw'])
        if not np.all(np.isfinite(q)) or abs(np.linalg.norm(q)-1)>1e-6:raise ValueError('invalid plane orientation')
        rotation=Rotation.from_quat(q);center=xyz(pose['position']);normal=rotation.apply([0,0,1])
        vertices=rotation.inv().apply(np.array([xyz(p) for p in gate['nominal_region']])-center)
        if not 3<=len(vertices)<=32 or not np.all(np.isfinite(vertices)) or np.max(abs(vertices[:,2]))>1e-7:raise ValueError('invalid nominal plane polygon')
        polygon=vertices[:,:2];edges=np.roll(polygon,-1,axis=0)-polygon
        lengths=np.linalg.norm(edges,axis=1)
        if np.any(lengths<1e-10):raise ValueError('degenerate polygon edge')
        inward=np.column_stack([-edges[:,1],edges[:,0]])/lengths[:,None]
        if np.sum(polygon[:,0]*np.roll(polygon[:,1],-1)-polygon[:,1]*np.roll(polygon[:,0],-1))<0:inward=-inward
        bounds=np.sum(inward*polygon,axis=1)
        if np.any(inward@polygon.T<bounds[:,None]-1e-8):raise ValueError('nonconvex polygon')
        extra=float(gate['center_error_m'])
        if gate['source_mask']==2:extra-=message['source_assessment']['assumed_pose_error_m']
        contacts=[];coplanar=False;offset=0.
        for coefficients,duration in zip(pieces,durations):
            plane=coefficients@normal;plane=plane.copy();plane[0]-=center@normal
            while len(plane)>1 and abs(plane[-1])<1e-10:plane=plane[:-1]
            if len(plane)==1:
                if abs(plane[0])<=1e-8:coplanar=True
            else:
                for at in unit_interval_roots(plane):
                    position=np.polynomial.polynomial.polyval(at,coefficients)
                    local=rotation.inv().apply(position-center)
                    if abs(local[2])>1e-7:raise ValueError('unresolved plane root residual')
                    margin=float(np.min(inward@local[:2]-bounds))
                    contacts.append(dict(time_s=float(offset+at*duration),nominal_margin_m=margin,
                                         position_budget_margin_m=margin-extra if np.isfinite(extra) and extra>=0 else None))
            offset+=duration
        contacts.sort(key=lambda p:p['time_s']);unique=[]
        for contact in contacts:
            if unique and abs(contact['time_s']-unique[-1]['time_s'])<1e-5:
                # Shared knots/repeated roots must retain the WORST margin.
                if contact['nominal_margin_m']<unique[-1]['nominal_margin_m']:unique[-1]=contact
            else:unique.append(contact)
        nominal=bool(unique) and not coplanar and all(p['nominal_margin_m']>=-1e-8 for p in unique)
        budget=nominal and all(p['position_budget_margin_m'] is not None and p['position_budget_margin_m']>=-1e-8 for p in unique)
        reports.append(dict(contact_count=len(unique),coplanar_piece=coplanar,contacts=unique,
                            nominal_contacts_inside=nominal,position_budget_contacts_inside=budget))
    if not 1<=len(reports)<=3:raise ValueError('invalid gate count')
    return dict(maximum_quintic_reconstruction_error_m=fit_error,gates=reports,
                nominal_contacts_inside=all(g['nominal_contacts_inside'] for g in reports),
                position_budget_contacts_inside=all(g['position_budget_contacts_inside'] for g in reports),
                path_clearance_checked=False,crossing_authorized=False)

def main():
    run=Path(sys.argv[1]);rows=[];contacts=Counter()
    for entry in json.loads((run/'unified_plan_replay.json').read_text()):
        message=entry['message']
        if message['status']!=1:continue
        result=audit_plan(message)
        result.update(epoch=message['target_epoch'],source_frame_index=message['source_frame_index'])
        rows.append(result)
        for g in result['gates']:contacts[g['contact_count']]+=1
    if not rows:raise ValueError('no recorded candidates')
    report=dict(candidates=len(rows),nominal_plane_contacts_inside=sum(r['nominal_contacts_inside'] for r in rows),
                position_budget_contacts_inside=sum(r['position_budget_contacts_inside'] for r in rows),
                contact_counts=dict(contacts),maximum_reconstruction_error_m=max(r['maximum_quintic_reconstruction_error_m'] for r in rows),
                path_clearance_checked=False,crossing_authorized=False,
                unresolved=['actual gate dimensions','complete vehicle swept envelope and attitude bounds',
                            'normal/in-plane error bounds','unobserved space and additional obstacles'],
                scope='All reconstructed quintic contacts with observed gate planes; NOT continuous swept-body collision clearance.')
    (run/'curve_plane_audit.json').write_text(json.dumps(report,indent=2))
    (run/'curve_plane_audit_frames.json').write_text(json.dumps(rows,indent=2))
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
