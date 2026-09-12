"""Conditional second-to-third gate tracker replay, never mission execution.
Uses recorded arrival/sample times, actual C++ source-pose transform/tracker,
and explicit reference/offset/processing-delay assumptions.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
from grid_evidence_io import load_verified_grid_evidence
from shadow_preview import shadow_frames

RESET_KEYS = ['xy_reset_counter','z_reset_counter','vxy_reset_counter','vz_reset_counter','heading_reset_counter']
def events_for(rows, pairs, telemetry, *, reference, yaw, offset_s, latency_s, start_ns, end_ns):
    origin=min(p['ir_source_ns'] for p in pairs)
    seconds=lambda ns:(ns-origin)/1e9
    poses=telemetry['/fmu/out/vehicle_local_position_v1']
    events=[];previous=None
    for p in poses:
        stamp=p['timestamp_sample']*1000;resets=tuple(p[k] for k in RESET_KEYS)
        valid=p['xy_valid'] and p['z_valid'] and p['heading_good_for_control'] and not p['dead_reckoning']
        if resets!=previous or not valid:
            events.append((p['receipt_ns'],0,f'R {seconds(stamp):.9f}'))
        previous=resets
        if valid:
            events.append((p['receipt_ns'],1,'P '+' '.join(map(str,[seconds(stamp),p['x'],p['y'],p['z'],p['heading']]))))
    by_id={p['id']:p for p in pairs}
    for row in rows:
        pair=by_id[row['source_sample_index']]
        source_ns=pair['ir_source_ns']+round(offset_s*1e9)
        ready_ns=max(pair['ir_receipt_ns'],pair['depth_receipt_ns'])+round(latency_s*1e9)
        # Wait for a source-time pose bracket to arrive; no future pose injected early.
        upper=next((p for p in poses if p['timestamp_sample']*1000>=source_ns),None)
        if upper:ready_ns=max(ready_ns,upper['receipt_ns'])
        ready_ns=max(ready_ns,source_ns)
        if not start_ns<=ready_ns<end_ns:continue
        fits=[(0,o) for o in row['baseline_obstacles']]+[(1,c['geometry']) for c in row['supplemental_candidates']]
        line='F '+' '.join(map(str,[row['source_sample_index'],seconds(source_ns),seconds(ready_ns),1,2,yaw,*reference,len(fits)]))
        for extra,o in fits:
            line+='\n'+' '.join(map(str,[extra,2 if o['kind']=='circle' else 1,o['quality'],int(o['partial']),*o['center'],*o['normal']]))
        events.append((ready_ns,2,line))
    return '\n'.join(e[2] for e in sorted(events,key=lambda e:e[:2]))+'\n',origin

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('binary',type=Path);ap.add_argument('analysis',type=Path);ap.add_argument('output',type=Path)
    args=ap.parse_args();a=args.analysis
    evidence=a/'grid_evidence.json';load_verified_grid_evidence(evidence)
    replay=json.loads((a/'replay_device_verified_300.json').read_text())
    pairs_path=a/'source_paired_frames_300/pairs.json';pairs=json.loads(pairs_path.read_text())
    for key,path in [('registration_evidence_sha256',evidence),('source_pair_manifest_sha256',pairs_path)]:
        if replay.get(key)!=hashlib.sha256(path.read_bytes()).hexdigest():raise ValueError('mismatched replay provenance')
    rows=shadow_frames(replay,pairs);telemetry=json.loads((a/'preview_telemetry.json').read_text())
    context=json.loads((a/'recorded_preview_context.json').read_text())
    # The published remembered hint is evidence for a reference hypothesis;
    # it is not a record of the adopted controller reference (not published).
    hints=[r for r in context['/offboard_mission/next_gate_hint'] if r['data'][0]==1 and r['receipt_ns']<1789043542369229266]
    reference=hints[-1]['data'][4:7]
    pose=min(telemetry['/fmu/out/vehicle_local_position_v1'],key=lambda p:abs(p['receipt_ns']-1789043542369229266))
    yaw=pose['heading']
    output=dict(scope='conditional tracker sensitivity, not actual mission replay or flight improvement',
        reference_basis='last published gate-2 remembered hint before gate-2 execution',reference=reference,
        yaw_basis='PX4 heading nearest gate-2 execution receipt',yaw=yaw,
        gate2_execution_receipt_ns=1789043542369229266,gate3_execution_receipt_ns=1789043546129604195,
        assumed_offset_s=[0.,.03162736502654512],assumed_additional_processing_s=[0.,.03,.08,.16],results=[])
    for offset in output['assumed_offset_s']:
        for delay in output['assumed_additional_processing_s']:
            for dz in [-.25,0.,.25]:
                ref=[reference[0],reference[1],reference[2]+dz]
                stream,origin=events_for(rows,pairs['pairs'],telemetry,reference=ref,yaw=yaw,offset_s=offset,latency_s=delay,
                    start_ns=1789043542369229266,end_ns=1789043546129604195)
                result=subprocess.run([str(args.binary)],input=stream,text=True,capture_output=True,check=True)
                records=[]
                for line in result.stdout.splitlines():
                    v=[float(x) for x in line.split()];record=dict(id=int(v[0]),source_relative_s=v[1],ready_relative_s=v[2],pose_available=bool(v[3]))
                    for index,name in enumerate(['baseline_candidate','baseline_confirmed','combined_candidate','combined_confirmed']):
                        k=4+5*index;record[name]=dict(valid=bool(v[k]),source_relative_s=v[k+1],target=v[k+2:k+5])
                    records.append(record)
                summary=dict(offset_s=offset,additional_processing_s=delay,reference_z_shift_m=dz,frames=len(records),
                    pose_available_frames=sum(r['pose_available'] for r in records),first={})
                for name in ['baseline_candidate','baseline_confirmed','combined_candidate','combined_confirmed']:
                    found=next((r for r in records if r[name]['valid']),None)
                    summary['first'][name]=None if found is None else dict(id=found['id'],ready_ns=origin+round(found['ready_relative_s']*1e9),
                        source_ns=origin+round(found[name]['source_relative_s']*1e9))
                output['results'].append(summary)
                if offset==.03162736502654512 and delay==.03 and dz==0.:
                    (a/'preview_sensitivity_nominal.tsv').write_text(stream)
                    (a/'preview_sensitivity_nominal_frames.json').write_text(json.dumps(records,indent=2)+'\n')
    output['inputs_sha256']={f:hashlib.sha256((a/f).read_bytes()).hexdigest() for f in ['replay_device_verified_300.json','preview_telemetry.json','recorded_preview_context.json']}
    args.output.write_text(json.dumps(output,indent=2)+'\n')
    for r in output['results']:
        if r['reference_z_shift_m']==0.:print(json.dumps(r))
if __name__=='__main__':main()
