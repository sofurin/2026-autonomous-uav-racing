"""Conditional tracker comparison using actual ROS join output and measured age.
The baseline and combined arms use the SAME join delivery times, isolating the
added geometry. This is not a flight-time comparison against a faster raw stream.
"""
import argparse,json,subprocess
from run_preview_sensitivity import events_for
from pathlib import Path

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('binary',type=Path);ap.add_argument('analysis',type=Path);ap.add_argument('runtime',type=Path)
    a=ap.parse_args();rows=json.loads((a.runtime/'ros_join_rows.json').read_text());by={r['source_sample_index']:r for r in rows}
    pairs=json.loads((a.analysis/'source_paired_frames_300/pairs.json').read_text())['pairs']
    telemetry=json.loads((a.analysis/'preview_telemetry.json').read_text());context=json.loads((a.analysis/'recorded_preview_context.json').read_text())
    start,end=1789043542369229266,1789043546129604195
    reference=[r for r in context['/offboard_mission/next_gate_hint'] if r['data'][0]==1 and r['receipt_ns']<start][-1]['data'][4:7]
    yaw=min(telemetry['/fmu/out/vehicle_local_position_v1'],key=lambda p:abs(p['receipt_ns']-start))['heading']
    for p in pairs:
        if p['id'] in by:p['ir_receipt_ns']=p['depth_receipt_ns']=p['ir_source_ns']+round(by[p['id']]['observed_delivery_age_s']*1e9)
    stream,origin=events_for(rows,pairs,telemetry,reference=reference,yaw=yaw,offset_s=.03162736502654512,latency_s=0.,start_ns=start,end_ns=end)
    result=subprocess.run([str(a.binary)],input=stream,text=True,capture_output=True,check=True)
    first={}
    for line in result.stdout.splitlines():
        v=[float(x) for x in line.split()]
        for idx,name in enumerate(['baseline_candidate','baseline_confirmed','combined_candidate','combined_confirmed']):
            if v[4+idx*5] and name not in first:first[name]=dict(sample=int(v[0]),ready_s=v[2])
    (a.runtime/'tracker_observed_age_input.txt').write_text(stream)
    (a.runtime/'tracker_observed_age_output.txt').write_text(result.stdout)
    (a.runtime/'tracker_observed_age_first.json').write_text(json.dumps(first,indent=2))
    print(json.dumps(first,indent=2))
if __name__=='__main__':main()
