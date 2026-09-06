"""Offline rectangular fallback with slab-conditioned whole-body support.

Uses the same finite path families and error parameters as causal center search.
Retains every prior selected path. Only body points potentially at the padded
gate plane constrain aperture edges; no flight authority is produced.
"""
import argparse
import copy
import json
from pathlib import Path
from collections import Counter
import numpy as np

from audit_swept_gate_replay import RecordedGateEnvelopes
from causal_center_candidate_search import refine_center_reference
from retime_candidates import request_from_message,solve_requests
from alignment_gate_candidate_search import alignment_options,assess
from joint_gate_candidate_search import time_options
from audit_candidate_dynamics import statistics
from compare_enclosed_search_replays import load_run


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset_root',type=Path);parser.add_argument('run');parser.add_argument('binary',type=Path)
    args=parser.parse_args();run=args.dataset_root/args.run
    prior,sources,previous,_=load_run(run);policy=prior['policy']
    if (policy['body_dimensions_m']!=[.4,.4,.2] or policy['center_from_imu_m']!=[0,0,0] or
            policy['attitude_error_deg']!=5 or policy['gate_half_thickness_m']!=0 or
            policy['maximum_acceleration_m_s2']!=3 or policy['maximum_ideal_tilt_deg']!=15):
        raise ValueError('same reviewed body/error/dynamics scenario required')
    contexts=RecordedGateEnvelopes(args.dataset_root);rows=[];requests_count=0
    for key,old in previous.items():
        row=copy.deepcopy(old);row['previously_selected']=old['selected'] is not None;row['trials']=[]
        if old['selected'] is None and (old['shape'],old['mask'])==(1,1):
            message=sources[key];context=contexts.context_for(message,np.deg2rad(5),0.,directional_normal_error=True)
            constraint=old['source_constraint']
            if constraint is not None:
                if (not 1<=constraint['samples']<=10 or len(constraint['source_frames'])!=constraint['samples'] or
                        max(constraint['source_frames'])!=key[1] or not 0<=constraint['oldest_age_s']<=.3):
                    raise ValueError('bounded causal source evidence required')
                bound=dict(constraint,lower=np.array(constraint['lower']),upper=np.array(constraint['upper']))
                refined=refine_center_reference(message,context,bound)
                if refined is not None:message,context,_=refined
            context['use_slab_clipped_support']=True
            base=request_from_message(message);options=[]
            for times in [t for group in time_options(base['durations']) for t in group]:
                request=copy.deepcopy(base);request['durations']=times
                options.append(dict(request=request,gate_knot_indices=[1],stage='time'))
            for option in alignment_options(base,context['gate_rotation'][:,2]):
                option['stage']='alignment';options.append(option)
            options.sort(key=lambda o:(sum(o['request']['durations'][:o['gate_knot_indices'][0]]),sum(o['request']['durations'])))
            results=solve_requests(args.binary,[o['request'] for o in options]);requests_count+=len(options)
            for result,option in zip(results,options):
                if result is None:row['trials'].append(dict(backend_rejected=True));continue
                trial=assess(message,result,option['request']['durations'],option['gate_knot_indices'],context,policy)
                row['trials'].append(trial)
                if trial.get('envelope',{}).get('status')=='enclosed':
                    row['selected']=dict(**trial,samples=result['samples'],request=option['request'],
                        gate_knot_indices=option['gate_knot_indices'],source='slab_clipped_support',stage=option['stage'],
                        checked_gate_center_m=context['gate_center'].tolist(),
                        edge_position_errors_m=context.get('edge_position_errors_m'),
                        normal_position_error_m=context['extra_normal_position_error_m'])
                    break
        if old['selected'] is not None and row['selected']!=old['selected']:
            raise ValueError('prior selection changed')
        rows.append(row)
        if len(rows)%100==0:print(f'checked {len(rows)}, selected {sum(r["selected"] is not None for r in rows)}',flush=True)
    added=[r for r in rows if not r['previously_selected'] and r['selected'] is not None]
    selected=[r for r in rows if r['selected'] is not None]
    if len(selected)-len(added)!=prior['selected']:raise ValueError('baseline coverage lost')
    epochs={}
    for epoch in sorted({r['epoch'] for r in rows}):
        ordered=sorted((sources[(r['epoch'],r['frame'])]['header']['stamp']['sec']*10**9+
            sources[(r['epoch'],r['frame'])]['header']['stamp']['nanosec'],r['frame']) for r in selected if r['epoch']==epoch)
        epochs[str(epoch)]=dict(selected=len(ordered),first_frame=ordered[0][1] if ordered else None,
            maximum_selected_source_gap_s=max(((b[0]-a[0])*1e-9 for a,b in zip(ordered,ordered[1:])),default=None))
    report=dict(analyzed=len(rows),selected=len(selected),previous_selected=prior['selected'],newly_enclosed=len(added),
        backend_requests=requests_count,added_source_keys=[[r['epoch'],r['frame']] for r in added],by_epoch=epochs,
        by_source={f'{s}_{m}':dict(count=sum((r['shape'],r['mask'])==(s,m) for r in rows),
            selected=sum((r['shape'],r['mask'])==(s,m) for r in selected)) for s,m in sorted({(r['shape'],r['mask']) for r in rows})},
        unresolved_trial_envelope_statuses=dict(Counter(t['envelope']['status'] for r in rows if r['selected'] is None for t in r['trials'] if 'envelope' in t)),
        added_crossing_delay_s=statistics([sum(r['selected']['metrics']['durations_s'][:r['selected']['gate_knot_indices'][0]])-r['original_durations_s'][0] for r in added]),
        policy=policy,history_policy=prior['history_policy'],path_clearance_checked=False,crossing_authorized=False,
        scope='Offline rectangular fallback with slab-conditioned support bounds under unchanged uncertainty; nominal gate model only, not whole-path or flight clearance.')
    (run/'slab_gate_search.json').write_text(json.dumps(report,indent=2))
    (run/'slab_gate_search_frames.json').write_text(json.dumps(rows,indent=2))
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
