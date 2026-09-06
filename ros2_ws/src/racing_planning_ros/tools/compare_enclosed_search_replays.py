"""Compare conditional gate-search results across exact-source recorded replays.

Separates new source availability from changes on shared source frames. A frame
without a published candidate is not counted as a search failure. Counts are
offline candidate paths under the reported assumptions, never flown crossings.
"""
import argparse
from collections import Counter
import json
from pathlib import Path

from retime_candidates import meets_policy


def stamp(message):
    s=message['header']['stamp']
    return s['sec']*10**9+s['nanosec']


def load_run(run):
    report=json.loads((run/'causal_center_search.json').read_text())
    raw=json.loads((run/'causal_center_search_frames.json').read_text())
    messages=[e['message'] for e in json.loads((run/'unified_plan_replay.json').read_text()) if e['message']['status']==1]
    key=lambda m:(m['target_epoch'],m['source_frame_index'])
    source={key(m):m for m in messages};rows={(r['epoch'],r['frame']):r for r in raw}
    if not 1<=len(messages)<=2000 or len(source)!=len(messages) or len(rows)!=len(raw):
        raise ValueError('bounded unique source and search records required')
    if report['analyzed']!=len(rows) or report['path_clearance_checked'] or report['crossing_authorized']:
        raise ValueError('uncertified consistent search report required')
    if not rows.keys()<=source.keys():raise ValueError('search lacks original source')
    if any(m['path_clearance_checked'] or m['crossing_authorized'] for m in messages):
        raise ValueError('uncertified original messages required')
    for k in source.keys()-rows.keys():
        if len(source[k]['planned_gates'])!=1 or source[k]['planned_gates'][0]['source_mask']!=3:
            raise ValueError('only the reviewed merged-opening skip is supported')
    selected={k:r for k,r in rows.items() if r['selected'] is not None}
    if len(selected)!=report['selected']:raise ValueError('selection count mismatch')
    for r in selected.values():
        s=r['selected'];env=s['envelope']
        if env['status']!='enclosed' or env['path_clearance_checked'] or env['crossing_authorized'] or not meets_policy(
                s['metrics'],report['policy']['maximum_acceleration_m_s2'],report['policy']['maximum_ideal_tilt_deg']):
            raise ValueError('selected path lacks required conditional checks')
    return report,source,rows,selected


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline',type=Path);parser.add_argument('candidate',type=Path)
    args=parser.parse_args()
    old,old_source,old_rows,old_selected=load_run(args.baseline)
    new,new_source,new_rows,new_selected=load_run(args.candidate)
    if old['policy']!=new['policy'] or old['history_policy']!=new['history_policy']:
        raise ValueError('same body, dynamics, error and history policies required')
    shared=old_source.keys()&new_source.keys()
    if any(old_source[k]['header']!=new_source[k]['header'] for k in shared):
        raise ValueError('shared frame source identity changed')
    retained=old_selected.keys()&new_selected.keys()
    added=new_selected.keys()-old_selected.keys()
    missing=old_selected.keys()-new_source.keys()
    unresolved=(old_selected.keys()&new_source.keys())-new_selected.keys()
    rows=[]
    for k in sorted(unresolved):
        a=old_source[k]['planned_gates'][0];b=new_source[k]['planned_gates'][0]
        rows.append(dict(epoch=k[0],frame=k[1],old_source_type=[a['shape'],a['source_mask']],
            new_source_type=[b['shape'],b['source_mask']],
            old_plane=a['plane_pose'],new_plane=b['plane_pose'],
            search_supported=k in new_rows))
    def summary(report,source,selected):
        epochs={}
        for epoch in sorted({k[0] for k in source}):
            keys=sorted(k for k in selected if k[0]==epoch)
            times=[stamp(source[k]) for k in keys]
            epochs[str(epoch)]=dict(selected=len(keys),first_frame=keys[0][1] if keys else None,
                last_frame=keys[-1][1] if keys else None,
                first_source_stamp_ns=times[0] if times else None,
                maximum_selected_source_gap_s=max(((b-a)*1e-9 for a,b in zip(times,times[1:])),default=None))
        return dict(published_source_candidates=len(source),analyzed=report['analyzed'],selected=len(selected),
            by_source=report['by_source'],by_epoch=epochs)
    before=summary(old,old_source,old_selected);after=summary(new,new_source,new_selected)
    first_gain={epoch:(before['by_epoch'][epoch]['first_source_stamp_ns']-r['first_source_stamp_ns'])*1e-9
        for epoch,r in after['by_epoch'].items() if r['first_source_stamp_ns'] is not None and
        epoch in before['by_epoch'] and before['by_epoch'][epoch]['first_source_stamp_ns'] is not None}
    report=dict(baseline=before,candidate=after,retained_selected_source_frames=len(retained),
        added_selected_from_new_source_frames=len(added-old_source.keys()),
        added_selected_on_shared_source_frames=len(added&old_source.keys()),
        prior_selected_without_current_published_candidate=sorted(missing),
        prior_selected_currently_unresolved=rows,
        first_selected_source_earlier_s=first_gain,
        shared_selected_source_type_changes=dict(Counter(
            f"{old_rows[k]['shape']}_{old_rows[k]['mask']}->{new_rows[k]['shape']}_{new_rows[k]['mask']}" for k in retained)),
        policy=new['policy'],path_clearance_checked=False,crossing_authorized=False,
        scope='Conditional offline gate envelope plus ideal dynamics. New source frames, shared-source changes and missing publications are distinct; not collision certification or measured flying speed.')
    if len(retained)+len(added)!=new['selected'] or len(retained)+len(missing)+len(unresolved)!=old['selected']:
        raise ValueError('source comparison partition failed')
    (args.candidate/'enclosed_search_comparison.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
