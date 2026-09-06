"""Offline four-piece transit search preserving source state and uncertainty.

Moves bounded pre/post-gate waypoints to set gate velocity and acceleration.
All proposals require whole-curve dynamics and continuous gate-envelope checks.
"""
import argparse
import copy
import json
from collections import Counter
from pathlib import Path
import numpy as np
from numpy.polynomial import polynomial as poly

from audit_candidate_dynamics import reconstruct_pieces, statistics
from audit_swept_gate_replay import RecordedGateEnvelopes
from causal_center_candidate_search import refine_center_reference
from compare_enclosed_search_replays import load_run
from retime_candidates import request_from_message, solve_requests
from alignment_gate_candidate_search import alignment_options, assess
from swept_gate_envelope import check_gate_envelope


def transit_acceleration(gate_up):
    up=np.asarray(gate_up,dtype=float)
    if up.shape!=(3,) or not np.all(np.isfinite(up)) or abs(np.linalg.norm(up)-1)>1e-6:
        raise ValueError('finite unit gate height axis required')
    if up[2]<0:up=-up
    if up[2]<np.cos(np.deg2rad(15)):return None
    acceleration=9.81*(up[2]*up-[0,0,1])
    return acceleration if np.linalg.norm(acceleration)<=3 else None


def transit_templates(base,normal):
    templates=[]
    for option in alignment_options(base,normal):
        r=copy.deepcopy(option['request'])
        gate,end=np.asarray(r['waypoints'][1:])
        if (gate-end)@normal<=.2:continue
        after=r['durations'][-1]/2
        if after<.25:continue
        r['waypoints'].insert(2,((gate+end)/2).tolist())
        r['durations']=[*r['durations'][:2],after,after]
        templates.append(r)
    return templates


def gate_derivatives(result,durations):
    if len(durations)!=4:raise ValueError('four pieces with gate at knot two required')
    pieces=reconstruct_pieces(result['samples'],durations)
    derivatives=np.array([pieces[2][1]/durations[2],2*pieces[2][2]/durations[2]**2])
    left=np.array([poly.polyval(1.,poly.polyder(pieces[1],order,axis=0))/durations[1]**order for order in (1,2)])
    if np.max(abs(derivatives-left))>1e-6:raise ValueError('gate derivatives discontinuous')
    return derivatives


def correct_transit(request,normal,derivatives,response,desired):
    normal=np.asarray(normal,dtype=float);derivatives=np.asarray(derivatives,dtype=float)
    response=np.asarray(response,dtype=float);desired=np.asarray(desired,dtype=float)
    if (normal.shape!=(3,) or abs(np.linalg.norm(normal)-1)>1e-6 or derivatives.shape!=(2,3) or
            response.shape!=(2,2) or desired.shape!=(2,3) or
            not np.all(np.isfinite(np.r_[normal,derivatives.ravel(),response.ravel(),desired.ravel()]))):
        raise ValueError('finite gate state response and unit normal required')
    if np.linalg.norm(response,2)<1e-6 or np.linalg.cond(response)>1e6:return None
    shift=np.linalg.solve(response,desired-derivatives)
    if np.max(np.linalg.norm(shift,axis=1))>.25:return None
    points=np.array(request['waypoints'],dtype=float);points[[0,2]]+=shift
    distance=float((np.asarray(request['start'])-points[1])@normal)
    lead=float((points[0]-points[1])@normal)
    departure=float((points[1]-points[2])@normal)
    terminal=float((points[1]-points[3])@normal)
    if not (.15<=lead<distance-.1 and .1<=departure<terminal-.1):return None
    adjusted=copy.deepcopy(request);adjusted['waypoints']=points.tolist()
    return adjusted,shift


def transit_options(binary,base,context):
    acceleration=transit_acceleration(context['gate_rotation'][:,1])
    if acceleration is None:return [],0,Counter({'gate_up_outside_policy':1})
    templates=transit_templates(base,context['gate_rotation'][:,2]);probes=[]
    for request in templates:
        probes.append(request)
        for waypoint in (0,2):
            probe=copy.deepcopy(request);probe['waypoints'][waypoint][0]+=.01;probes.append(probe)
    results=solve_requests(binary,probes) if probes else []
    options=[];rejected=Counter()
    for i,request in enumerate(templates):
        group=results[3*i:3*i+3]
        if any(r is None for r in group):rejected['backend_probe_rejected']+=1;continue
        derivatives=[gate_derivatives(r,request['durations']) for r in group]
        response=np.column_stack([(d[:,0]-derivatives[0][:,0])/.01 for d in derivatives[1:]])
        for speed in (.6,.9,1.2):
            desired=np.array([-speed*context['gate_rotation'][:,2],acceleration])
            corrected=correct_transit(request,context['gate_rotation'][:,2],derivatives[0],response,desired)
            if corrected is None:rejected['correction_bounds']+=1;continue
            adjusted,shift=corrected
            options.append(dict(request=adjusted,gate_knot_indices=[2],desired_gate_derivatives=desired.tolist(),
                                pre_post_waypoint_shifts_m=shift.tolist(),gate_speed_m_s=speed))
    return options,len(probes),rejected


def height_refinement_targets(desired,gate_up):
    desired=np.asarray(desired,dtype=float);up=np.asarray(gate_up,dtype=float)
    if desired.shape!=(2,3) or up.shape!=(3,) or abs(np.linalg.norm(up)-1)>1e-6 or not np.all(np.isfinite(np.r_[desired.ravel(),up])):
        raise ValueError('finite gate derivatives and unit height axis required')
    return [desired+np.array([velocity*up,acceleration*up]) for velocity in (-.03,0.,.03)
            for acceleration in (-.1,0.,.1) if velocity!=0 or acceleration!=0]


def refined_transit_options(binary,base,context,previous):
    options,count,_=transit_options(binary,base,context)
    if len(previous['trials'])>len(options):raise ValueError('prior proposal ordering changed')
    # Pick at most three distinct duration families from the previous trial log.
    # Failure witness margins only rank proposals; they never accept a path.
    ranked=sorted((i for i,t in enumerate(previous['trials']) if 'envelope' in t),
        key=lambda i:previous['trials'][i]['envelope'].get('witness_margin_m',0.),reverse=True)
    chosen=[];durations=set()
    for i in ranked:
        times=tuple(options[i]['request']['durations'])
        if times in durations:continue
        chosen.append(options[i]);durations.add(times)
        if len(chosen)==3:break
    probes=[]
    for option in chosen:
        probes.append(option['request'])
        for waypoint in (0,2):
            probe=copy.deepcopy(option['request']);probe['waypoints'][waypoint][0]+=.01;probes.append(probe)
    results=solve_requests(binary,probes) if probes else []
    count+=len(probes);refined=[];rejected=Counter()
    for i,option in enumerate(chosen):
        group=results[3*i:3*i+3]
        if any(r is None for r in group):rejected['backend_refinement_probe_rejected']+=1;continue
        derivative=[gate_derivatives(r,option['request']['durations']) for r in group]
        response=np.column_stack([(d[:,0]-derivative[0][:,0])/.01 for d in derivative[1:]])
        original=copy.deepcopy(option['request']);points=np.asarray(original['waypoints'])
        original_shift=np.asarray(option['pre_post_waypoint_shifts_m']);points[[0,2]]-=original_shift
        original['waypoints']=points.tolist()
        original_derivative=derivative[0]-response@original_shift
        for desired in height_refinement_targets(option['desired_gate_derivatives'],context['gate_rotation'][:,1]):
            corrected=correct_transit(original,context['gate_rotation'][:,2],original_derivative,response,desired)
            if corrected is None:rejected['refined_correction_bounds']+=1;continue
            request,shift=corrected
            refined.append(dict(request=request,gate_knot_indices=[2],desired_gate_derivatives=desired.tolist(),
                pre_post_waypoint_shifts_m=shift.tolist(),gate_speed_m_s=option['gate_speed_m_s']))
    return refined,count,rejected


def reserve_tier(selected,context):
    pieces=reconstruct_pieces(selected['samples'],selected['metrics']['durations_s'])
    for reserve in (.01,.005,.003,.001):
        tightened=copy.deepcopy(context)
        errors=np.asarray(context.get('edge_position_errors_m',[context['extra_position_error_m']]*len(context['opening_polygon'])))
        tightened['edge_position_errors_m']=(errors+reserve).tolist()
        if check_gate_envelope(pieces,selected['metrics']['durations_s'],**tightened)['status']=='enclosed':return reserve
    return 0.


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset_root',type=Path);parser.add_argument('run');parser.add_argument('binary',type=Path)
    parser.add_argument('--refine-height',action='store_true')
    args=parser.parse_args();run=args.dataset_root/args.run
    causal,sources,causal_rows,_=load_run(run)
    previous_stage='transit' if args.refine_height else 'attitude'
    output_stage='transit_refined' if args.refine_height else 'transit'
    prior=json.loads((run/f'gate_{previous_stage}_search.json').read_text())
    previous=json.loads((run/f'gate_{previous_stage}_search_frames.json').read_text())
    if (prior['policy']!=causal['policy'] or prior['history_policy']!=causal['history_policy'] or
            len(previous)!=len(causal_rows) or {(r['epoch'],r['frame']) for r in previous}!=set(causal_rows) or
            sum(r['selected'] is not None for r in previous)!=prior['selected']):raise ValueError('aligned baseline required')
    policy=prior['policy']
    if (policy['body_dimensions_m']!=[.4,.4,.2] or policy['center_from_imu_m']!=[0,0,0] or
            policy['attitude_error_deg']!=5 or policy['gate_half_thickness_m']!=0 or
            policy['maximum_acceleration_m_s2']!=3 or policy['maximum_ideal_tilt_deg']!=15):raise ValueError('unchanged policy required')
    contexts=RecordedGateEnvelopes(args.dataset_root);rows=[];requests_count=0;rejections=Counter()
    for old in previous:
        key=old['epoch'],old['frame']
        row=copy.deepcopy(old);row.update(previously_selected=old['selected'] is not None,trials=[],alternative_selected=old.get('alternative_selected'))
        if (old['shape'],old['mask'])==(1,1):
            message=sources[key];context=contexts.context_for(message,np.deg2rad(5),0.,directional_normal_error=True)
            constraint=old['source_constraint']
            if constraint is not None:
                if (not 1<=constraint['samples']<=10 or len(constraint['source_frames'])!=constraint['samples'] or
                        max(constraint['source_frames'])!=key[1] or not 0<=constraint['oldest_age_s']<=.3):raise ValueError('bounded causal history required')
                refined=refine_center_reference(message,context,dict(constraint,lower=np.array(constraint['lower']),upper=np.array(constraint['upper'])))
                if refined is not None:message,context,_=refined
            context['use_slab_clipped_support']=True
            old_reserve=reserve_tier(old['selected'],context) if old['selected'] is not None else -1.
            row['previous_reserve_tier_m']=old_reserve if old_reserve>=0 else None
            options,count,rejected=(refined_transit_options(args.binary,request_from_message(message),context,old) if args.refine_height
                else transit_options(args.binary,request_from_message(message),context))
            requests_count+=count;rejections.update(rejected)
            results=solve_requests(args.binary,[o['request'] for o in options]) if options else []
            requests_count+=len(options);best=None
            previous_alternative=old.get('alternative_selected')
            best_reserve=max(old_reserve,previous_alternative['additional_edge_reserve_m'] if previous_alternative else -1.)
            for result,option in zip(results,options):
                if result is None:row['trials'].append(dict(backend_rejected=True));continue
                residual=float(np.max(abs(gate_derivatives(result,option['request']['durations'])-option['desired_gate_derivatives'])))
                if residual>1e-6:raise ValueError('backend gate state correction failed')
                trial=assess(message,result,option['request']['durations'],[2],context,policy)
                trial['gate_derivative_residual']=residual;row['trials'].append(trial)
                if trial.get('envelope',{}).get('status')!='enclosed':continue
                candidate=dict(**trial,**option,samples=result['samples'],source='gate_transit',
                    checked_gate_center_m=context['gate_center'].tolist(),edge_position_errors_m=context.get('edge_position_errors_m'),
                    normal_position_error_m=context['extra_normal_position_error_m'])
                reserve=reserve_tier(candidate,context);candidate['additional_edge_reserve_m']=reserve
                if reserve>best_reserve:best=candidate;best_reserve=reserve
                if best is not None and best_reserve>=.003:break
            if old['selected'] is None:row['selected']=best
            elif best is not None:row['alternative_selected']=best
        row['alternative_improved_this_stage']=row['alternative_selected'] is not None and row['alternative_selected']!=old.get('alternative_selected')
        if old['selected'] is not None and row['selected']!=old['selected']:raise ValueError('prior choice changed')
        rows.append(row)
        if len(rows)%100==0:print(f'checked {len(rows)}, selected {sum(r["selected"] is not None for r in rows)}',flush=True)
    added=[r for r in rows if not r['previously_selected'] and r['selected'] is not None]
    selected=[r for r in rows if r['selected'] is not None]
    if len(selected)-len(added)!=prior['selected']:raise ValueError('baseline lost')
    epochs={}
    for epoch in sorted({r['epoch'] for r in rows}):
        ordered=sorted((sources[(r['epoch'],r['frame'])]['header']['stamp']['sec']*10**9+
            sources[(r['epoch'],r['frame'])]['header']['stamp']['nanosec'],r['frame']) for r in selected if r['epoch']==epoch)
        epochs[str(epoch)]=dict(selected=len(ordered),first_frame=ordered[0][1] if ordered else None,
            maximum_selected_source_gap_s=max(((b[0]-a[0])*1e-9 for a,b in zip(ordered,ordered[1:])),default=None))
    report=dict(analyzed=len(rows),selected=len(selected),previous_selected=prior['selected'],newly_enclosed=len(added),
        added_source_keys=[[r['epoch'],r['frame']] for r in added],by_epoch=epochs,backend_requests=requests_count,
        proposal_rejections=dict(rejections),improved_reserve_alternatives=[[r['epoch'],r['frame']] for r in rows if r['alternative_improved_this_stage']],
        retained_or_improved_alternatives=sum(r['alternative_selected'] is not None for r in rows),
        added_reserve_tiers_m=dict(Counter(str(r['selected']['additional_edge_reserve_m']) for r in added)),
        added_crossing_delay_s=statistics([sum(r['selected']['metrics']['durations_s'][:2])-r['original_durations_s'][0] for r in added]),
        unresolved_trial_envelope_statuses=dict(Counter(t['envelope']['status'] for r in rows if r['selected'] is None for t in r['trials'] if 'envelope' in t)),
        policy=policy,history_policy=prior['history_policy'],
        search_policy=dict(maximum_options_per_source=24 if args.refine_height else 108,gate_speeds_m_s=[.6,.9,1.2],maximum_waypoint_shift_m=.25,
            minimum_pre_gate_distance_m=.15,minimum_post_gate_distance_m=.1,minimum_end_separation_m=.1,
            acceleration='aligned upward gate axis, zero gate-height acceleration',
            reserve_tiers_m=[.01,.005,.003,.001,0],early_stop_reserve_m=.003,
            height_refinement=args.refine_height,maximum_refined_duration_families=3,
            height_velocity_offsets_m_s=[-.03,0,.03] if args.refine_height else [0],
            height_acceleration_offsets_m_s2=[-.1,0,.1] if args.refine_height else [0]),
        path_clearance_checked=False,crossing_authorized=False,
        scope='Offline nominal gate envelope and whole-curve dynamics only, unchanged errors; no whole-path or flight clearance.')
    (run/f'gate_{output_stage}_search.json').write_text(json.dumps(report,indent=2))
    (run/f'gate_{output_stage}_search_frames.json').write_text(json.dumps(rows,indent=2))
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
