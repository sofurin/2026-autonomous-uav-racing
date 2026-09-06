"""Independent source/geometry audit of the unified shadow's recorded replay.

Usage: python3 -s verify_unified_passage_replay.py DATASET_ROOT RUN BASELINE
Needs the local subset.tar and replay JSON; has no flight or live ROS publishers.
"""
import bisect, copy, json, sys
from collections import Counter
from pathlib import Path
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation, Slerp
from scipy.optimize import linprog
from passage_subset import Subset, header_ns

root=Path(sys.argv[1]);run=root/sys.argv[2];baseline=root/sys.argv[3]
rectangle_quality_only='--rectangle-quality-only' in sys.argv[4:]
data=Subset(root/'subset.tar')
def read(path,key):return [r['message'] for r in json.loads((path/(key+'_replay.json')).read_text())]
def ns(m):return m['header']['stamp']['sec']*10**9+m['header']['stamp']['nanosec']
def xyz(p):return np.array([p[k] for k in 'xyz'])
def rot(q):return Rotation.from_quat([q[k] for k in 'xyzw'])
fulls=read(run,'unified_batch');plans=read(run,'unified_plan')
expected=[header_ns(m) for stamp,m in data.records('/camera/realsense2_camera/depth/image_rect_raw/compressedDepth')
          if data.t0+267_000_000_000<=stamp<=data.t0+365_000_000_000]
assert len(fulls)==len(expected)==2938 and [ns(m) for m in fulls]==expected
changed_quality=0
before=read(baseline,'unified_batch')
if rectangle_quality_only:
    assert len(before)==len(fulls)
    for old,new in zip(before,fulls):
        a,b=copy.deepcopy(old),copy.deepcopy(new)
        assert len(a['detections'])==len(b['detections'])
        for x,y in zip(a['detections'],b['detections']):
            if x!=y:
                assert x['shape']==y['shape']==1 and not x['is_partial'] and not y['is_partial']
                assert y['detection_quality']>=x['detection_quality'] and y['geometry_confidence']>=x['geometry_confidence']
                changed_quality+=1
            for k in ('detection_quality','geometry_confidence'):x.pop(k);y.pop(k)
        assert a==b,'source/geometry/type/metadata changed'
else:assert before==fulls,'public detector output changed'
for key in ('unified_valid','unified_guidance','unified_centered'):
    assert read(run,key)==read(baseline,key),key+' changed'
fulls={m['source_frame_index']:m for m in fulls}
assessments={(a['target_epoch'],a['source_frame_index'],ns(a)):a for a in read(run,'assessment') if a['status'] in (1,2,6)}
params=json.loads((root/'recorded_openvins_parameters.json').read_text())
prefix='openvins.imu_from_camera_depth_optical.'
ep=np.array([params[prefix+'translation.'+k] for k in 'xyz'])
er=Rotation.from_quat([params[prefix+'rotation.'+k] for k in 'xyzw'])
offset=round(params['openvins.camera_to_imu_offset_s']*1e9)
odom=[m for _,m in data.records('/ov_msckf/odomimu')];times=[header_ns(m) for m in odom]
def transform(stamp):
    query=stamp+offset;i=bisect.bisect_left(times,query);assert 0<i<len(times)
    assert times[i]-times[i-1]<=100_000_000
    alpha=(query-times[i-1])/(times[i]-times[i-1]);a,b=odom[i-1].pose.pose,odom[i].pose.pose
    p=sum(w*np.array([getattr(v.position,k) for k in 'xyz']) for v,w in ((a,1-alpha),(b,alpha)))
    r=Slerp([0,1],Rotation.from_quat([[getattr(v.orientation,k) for k in 'xyzw'] for v in (a,b)]))(alpha)
    return p+r.apply(ep),r*er,p
def constraints(p):
    e=np.roll(p,-1,axis=0)-p
    n=np.column_stack([-e[:,1],e[:,0]])/np.linalg.norm(e,axis=1)[:,None]
    if np.sum(p[:,0]*np.roll(p[:,1],-1)-p[:,1]*np.roll(p[:,0],-1))<0:n=-n
    return n,np.sum(n*p,axis=1)
def area(polygons):
    rows=[constraints(p) for p in polygons];n=np.concatenate([r[0] for r in rows]);b=np.concatenate([r[1] for r in rows])
    vertices=[]
    for i in range(len(b)):
        for j in range(i):
            if abs(np.linalg.det(n[[i,j]]))<1e-10:continue
            v=np.linalg.solve(n[[i,j]],b[[i,j]])
            if np.all(n@v>=b-1e-9):vertices.append(v)
    return 0. if len(vertices)<3 else float(ConvexHull(np.array(vertices)).volume)
def same_points(a,b):
    assert a.shape==b.shape
    assert np.max(np.min(np.linalg.norm(a[:,None,:]-b[None,:,:],axis=2),axis=1))<1e-7
seen=set();ids={};rows=[];gates_count=0;budget_count=0;source_masks=Counter();prefixes=Counter()
budget_results=Counter()
for m in plans:
    assert m['shadow_only'] and m['candidate_only'] and not m['crossing_authorized'] and not m['path_clearance_checked']
    if m['status']!=1:
        assert not m['planned_gates'] and not m['trajectory_samples'] and not m['piece_durations_s'] and not m['trajectory_content_id_sha256']
        continue
    key=(m['target_epoch'],m['source_frame_index'],ns(m));assert key not in seen;seen.add(key)
    a=assessments[key];assert m['source_assessment']==a
    full=fulls[key[1]];assert ns(full)==key[2]
    if key[0] in ids:assert ids[key[0]]==m['target_id'],'target switched within epoch'
    ids[key[0]]=m['target_id'];assert len(set(ids.values()))==len(ids)
    p,r,head=transform(key[2]);assert np.linalg.norm(xyz(m['start_position'])-head)<1e-7
    gates=m['planned_gates'];n=len(gates);assert 1<=n<=3 and gates[0]['track_id']==m['target_id']
    assert len({g['track_id'] for g in gates})==n and len(m['piece_durations_s'])==n+1
    assert len(m['trajectory_samples'])==32*(n+1)+1 and len(m['trajectory_content_id_sha256'])==64
    assert sum(m['piece_durations_s'])<=10.+1e-8
    prefixes[n]+=1
    for i,g in enumerate(gates):
        assert g['support_samples']>=3 and len(g['nominal_region'])>=3
        center=xyz(g['plane_pose']['position']);q=rot(g['plane_pose']['orientation'])
        vertices=np.array([xyz(v) for v in g['nominal_region']]);local=q.inv().apply(vertices-center)
        assert np.max(np.abs(local[:,2]))<1e-7
        target=q.inv().apply(xyz(g['crossing_target'])-center);normal,bounds=constraints(local[:,:2])
        assert abs(target[2])<1e-7 and np.all(normal@target[:2]>=bounds-1e-8)
        assert np.linalg.norm(xyz(m['trajectory_samples'][(i+1)*32])-xyz(g['crossing_target']))<1e-7
        source_masks[g['source_mask']]+=1;gates_count+=1;polygons=[]
        if g['source_mask']&2:
            assert a['status']==2 and g['shape']==1
            assert np.linalg.norm(center-(p+r.apply(xyz(a['plane_pose']['position']))))<1e-7
            partial=p+r.apply(np.array([xyz(v) for v in a['feasible_polygon']]))
            polygons.append(q.inv().apply(partial-center)[:,:2])
            assert g['normal_error_rad']<0 and g['in_plane_error_rad']<0
            if g['source_mask']==2:same_points(vertices,partial)
        if g['source_mask']&1:
            candidates=[d for d in full['detections'] if not d['is_partial'] and d['shape']==g['shape']
                        and np.linalg.norm(p+r.apply(xyz(d['pose']['position']))-center)<(.3 if g['source_mask']==3 else 1e-7)]
            assert len(candidates)==1
            d=candidates[0];fc=p+r.apply(xyz(d['pose']['position']));fq=r*rot(d['pose']['orientation'])
            margin=a['assumed_tracking_error_m']+a['assumed_safety_margin_m']
            if d['shape']==1:
                hx=.5*(d['nominal_opening_width_m']-a['assumed_plane_body_width_m'])-margin
                hy=.5*(d['nominal_opening_height_m']-a['assumed_plane_body_height_m'])-margin
                v=np.array([[-hx,-hy,0],[hx,-hy,0],[hx,hy,0],[-hx,hy,0]])
                assert g['in_plane_error_rad']<0
            else:
                radius=d['nominal_opening_radius_m']-.5*np.hypot(a['assumed_plane_body_width_m'],a['assumed_plane_body_height_m'])-margin
                v=np.array([[radius*np.cos(k*2*np.pi/32),radius*np.sin(k*2*np.pi/32),0] for k in range(32)])
            full_region=fc+fq.apply(v);polygons.append(q.inv().apply(full_region-center)[:,:2])
            if g['source_mask']==1:same_points(vertices,full_region)
        assert g['complete_frame']==bool(g['source_mask']&1)
        if g['source_mask']==3:assert abs(area(polygons)-area([local[:,:2]]))<1e-7
        # Independent LP checks the advertised extra positional erosion only.
        extra=g['center_error_m']
        if g['source_mask']==2:extra-=a['assumed_pose_error_m']
        lp=linprog([0.,0.,-1.],A_ub=np.column_stack([-normal,np.ones(len(normal))]),b_ub=-bounds,
                   bounds=[(None,None),(None,None),(0,None)],method='highs')
        assert lp.success and abs(lp.x[2]-extra)>1e-7
        assert g['error_region_checked'] and g['error_region_nonempty']==bool(lp.x[2]>extra)
        budget_count+=1;budget_results['nonempty' if g['error_region_nonempty'] else 'empty']+=1
    assert np.linalg.norm(xyz(m['trajectory_samples'][0])-head)<1e-7
    assert np.linalg.norm(xyz(m['trajectory_samples'][-1])-xyz(m['terminal_position']))<1e-7
    rows.append(dict(epoch=key[0],frame=key[1],source_s=(key[2]-data.t0)/1e9,id=m['target_id'],
                     mask=gates[0]['source_mask'],support=gates[0]['support_samples'],gates=n))
assert rows
windows={}
for epoch in sorted(ids):
    subset=[r for r in rows if r['epoch']==epoch]
    changes=[dict(before=x,after=y,gap_s=y['source_s']-x['source_s']) for x,y in zip(subset,subset[1:]) if x['mask']!=y['mask']]
    windows[epoch]=dict(candidates=len(subset),target_id=ids[epoch],first_s=subset[0]['source_s'],last_s=subset[-1]['source_s'],transitions=changes)
report=dict(source_images=2938,old_public_outputs_identical=changed_quality==0,
    full_rectangle_quality_only_changes=changed_quality,old_public_geometry_and_booleans_identical=True,candidates=len(rows),
    status_counts=dict(Counter(m['status'] for m in plans)),planned_gate_counts=dict(prefixes),source_masks=dict(source_masks),
    current_source_geometry_independently_verified=gates_count,independent_position_budget_checks=budget_count,
    position_budget_results=dict(budget_results),
    deduplicated_source_candidates=True,one_target_id_per_epoch=True,windows=windows,
    path_clearance_checked=False,crossing_authorized=False,
    note='Slowed bag replay does not measure real-time flight speed. Positional LP is not swept-path clearance.')
(run/'unified_pipeline_verified.json').write_text(json.dumps(report,indent=2))
(run/'unified_pipeline_candidates.json').write_text(json.dumps(rows,indent=2))
print(json.dumps(report,indent=2))
