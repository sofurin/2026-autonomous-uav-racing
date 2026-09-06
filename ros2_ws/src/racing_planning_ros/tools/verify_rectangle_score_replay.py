"""Exact-source diagnosis of the fixed recorded rectangular score hold.

Usage: python3 -s verify_rectangle_score_replay.py DATASET_ROOT NEW_RUN BASELINE
Run verify_unified_passage_replay.py --rectangle-quality-only first.
"""
import json,re,sys
from pathlib import Path
root=Path(sys.argv[1]);new=root/sys.argv[2];old=root/sys.argv[3]
def read(run,key):return [r['message'] for r in json.loads((run/(key+'_replay.json')).read_text())]
def ns(m):return m['header']['stamp']['sec']*10**9+m['header']['stamp']['nanosec']
before={m['source_frame_index']:m for m in read(old,'unified_batch')}
after={m['source_frame_index']:m for m in read(new,'unified_batch')}
def assessments(run):return {m['source_frame_index']:m for m in read(run,'assessment') if m['status'] in (1,2,6)}
assert assessments(old)==assessments(new),'partial image geometry changed'
fixed=[]
for i in range(1003,1166):
    for a,b in zip(before[i]['detections'],after[i]['detections']):
        if a['shape']==1 and not a['is_partial'] and a['detection_quality']<.5:
            assert b['detection_quality']>=.5
            fixed.append(dict(frame=i,before=a['detection_quality'],after=b['detection_quality']))
assert fixed
store={}
for line in (new/'unified_passage_shadow_replay.log').read_text().splitlines():
    if 'stage=unified_image ' not in line:continue
    f=dict(re.findall(r'(\w+)=([^\s]+)',line));store[int(f['source_frame'])]=f
admitted=[r for r in fixed if store[r['frame']]['full_reason']=='0']
assert admitted
for r in admitted:
    assert store[r['frame']]['store_status']=='1' and store[r['frame']]['target_id']=='5', (r,store[r['frame']])
def candidates(run):return [m for m in read(run,'unified_plan') if m['status']==1 and m['target_epoch']==1]
a,b=candidates(old),candidates(new)
window=[m for m in b if 1001<=m['source_frame_index']<=1171]
assert window and all(m['target_id']==5 for m in window)
largest=max((ns(y)-ns(x))/1e9 for x,y in zip(window,window[1:]))
assert largest<.3,'the old multi-second hold remains'
last_full=max((m for m in b if m['planned_gates'][0]['source_mask']==1 and m['source_frame_index']<1171),key=ns)
next_partial=next(m for m in b if m['source_frame_index']>last_full['source_frame_index'] and m['planned_gates'][0]['source_mask']==2)
sample={i:dict(before=before[i]['detections'][0]['detection_quality'],after=after[i]['detections'][0]['detection_quality']) for i in (1001,1003,1011,1051,1101,1163)}
report=dict(fixed_low_quality_current_images=len(fixed),admitted_fixed_full_images=len(admitted),
    rejected_full_product_frames=len(fixed)-len(admitted),quality_before_range=[min(r['before'] for r in fixed),max(r['before'] for r in fixed)],
    quality_after_range=[min(r['after'] for r in fixed),max(r['after'] for r in fixed)],sample_scores=sample,
    admitted_fixed_images_ready_with_same_target_id=True,partial_assessment_images_identical=True,
    maximum_candidate_gap_in_former_hold_s=largest,complete_to_partial_gap_s=(ns(next_partial)-ns(last_full))/1e9,
    complete_to_partial_support_samples=[last_full['planned_gates'][0]['support_samples'],next_partial['planned_gates'][0]['support_samples']],
    scope='Recorded current-image confidence hold, not measured old-controller flight speed.')
(new/'rectangle_score_verified.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
