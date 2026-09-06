"""Compare complete recorded replays after changing detector scan scheduling.

Counts source observations and planner availability, not collision-checked paths
or flown speed. Requires identical image frame IDs/stamps and only explicit scan
scheduling parameter changes. Processing latency is from local slowed-replay logs.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import re

import numpy as np
import yaml


def read(run, name):
    return [e['message'] for e in json.loads((run/(name+'_replay.json')).read_text())]


def stamp(message):
    s = message['header']['stamp']
    return s['sec']*10**9+s['nanosec']


def summarize(run):
    batches = read(run, 'unified_batch')
    frames = [m['source_frame_index'] for m in batches]
    if len(frames) != len(set(frames)) or frames != sorted(frames):
        raise ValueError('unique ordered image frames required')
    source = {m['source_frame_index']: m for m in batches}
    plans = read(run, 'unified_plan')
    candidates = [m for m in plans if m['status'] == 1]
    keys = [(m['target_epoch'],m['source_frame_index']) for m in candidates]
    if len(keys) != len(set(keys)): raise ValueError('unique source candidates required')
    if any(m['crossing_authorized'] or m['path_clearance_checked'] for m in plans):
        raise ValueError('uncertified offline replay required')
    epochs = {}
    for epoch in sorted({m['target_epoch'] for m in candidates}):
        group = [m for m in candidates if m['target_epoch'] == epoch]
        times = [stamp(m) for m in group]
        gaps = np.diff(times)*1e-9
        epochs[str(epoch)] = dict(candidates=len(group), first_frame=group[0]['source_frame_index'],
            last_frame=group[-1]['source_frame_index'],
            median_source_gap_s=None if len(gaps)==0 else float(np.median(gaps)),
            maximum_source_gap_s=None if len(gaps)==0 else float(max(gaps)),
            source_types=dict(Counter(f"{m['planned_gates'][0]['shape']}_{m['planned_gates'][0]['source_mask']}" for m in group)))
    log = (run/'unified_passage_shadow_replay.log').read_text()
    images = []
    for line in log.splitlines():
        if 'stage=unified_image ' in line:
            images.append(dict(re.findall(r'(\w+)=([^\s]+)',line)))
    detection_log = (run/'square_gate_detector_replay.log').read_text()
    latency = re.findall(r'processed (\d+) frames; detections=(\d+); mean=([\d.]+) ms; window_p50=([\d.]+) ms; window_p95=([\d.]+) ms; window_max=([\d.]+) ms', detection_log)
    booleans = {}
    for name in ('unified_valid','unified_guidance','unified_centered'):
        values = read(run, name)
        if len(values) != len(batches): raise ValueError('legacy boolean/source coverage mismatch')
        booleans[name] = {frame:bool(v['data']) for frame,v in zip(frames,values)}
    summary = dict(images=len(batches),full_image_scans=sum(m['is_full_frame'] for m in batches),
        full_dual_shape_scans=sum(m['is_full_frame'] and m['evaluated_shape_mask']==3 for m in batches),
        source_candidates=len(candidates),by_epoch=epochs,
        adapter_reasons=dict(Counter(m['full_reason'] for m in images)),
        store_ready_images=sum(m['store_status']=='1' for m in images),
        ready_images_skipped_as_not_latest=sum(m['store_status']=='1' and m['latest']=='0' for m in images),
        incomplete_frame_rejections_with_quality_full_detection=sum(
            m['full_reason']=='7' and any(not d['is_partial'] and
                min(d['detection_quality'],d['geometry_confidence'])>=.5
                for d in source[int(m['source_frame'])]['detections']) for m in images),
        legacy_true={k:sum(v.values()) for k,v in booleans.items()},
        local_latency=None if not latency else dict(last_logged_frame=int(latency[-1][0]),
            cumulative_mean_ms=float(latency[-1][2]),last_window_p95_ms=float(latency[-1][4]),
            maximum_logged_window_p95_ms=max(float(v[4]) for v in latency)))
    return summary, source, dict(zip(keys,candidates)), booleans


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline',type=Path); parser.add_argument('candidate',type=Path)
    parser.add_argument('--require-legacy-identical',action='store_true',
        help='Require exact legacy booleans and unchanged existing full dual-shape batches.')
    args=parser.parse_args()
    a,src_a,plan_a,bool_a=summarize(args.baseline)
    b,src_b,plan_b,bool_b=summarize(args.candidate)
    if src_a.keys()!=src_b.keys() or any(src_a[k]['header']!=src_b[k]['header'] for k in src_a):
        raise ValueError('exact recorded source coverage mismatch')
    configs=[]
    for run in (args.baseline,args.candidate):
        configs.append(yaml.safe_load((run/'square_gate_detector_replay.yaml').read_text())['square_gate_detector']['ros__parameters'])
    changes={k:[configs[0].get(k),configs[1].get(k)] for k in configs[0].keys()|configs[1].keys() if configs[0].get(k)!=configs[1].get(k)}
    if not changes or set(changes)-{'lookahead_detection_divisor','full_frame_batch_every_frame'}:
        raise ValueError('only explicit detector scan scheduling may differ')
    for name in ('partial_passage_assessment','unified_passage_shadow'):
        if yaml.safe_load((args.baseline/(name+'_replay.yaml')).read_text()) != yaml.safe_load((args.candidate/(name+'_replay.yaml')).read_text()):
            raise ValueError('other node configuration changed')
    legacy={k:dict(gained=sum(not bool_a[k][f] and bool_b[k][f] for f in src_a),
                       lost=sum(bool_a[k][f] and not bool_b[k][f] for f in src_a)) for k in bool_a}
    old_full = [f for f,m in src_a.items() if m['is_full_frame'] and m['evaluated_shape_mask']==3]
    changed_full = [f for f in old_full if src_a[f]!=src_b[f]]
    if args.require_legacy_identical and (any(legacy[k]['gained'] or legacy[k]['lost'] for k in legacy) or changed_full):
        raise ValueError('legacy outputs or reusable full-frame batches changed')
    report=dict(baseline=a,candidate=b,parameter_changes=changes,exact_source_coverage=True,
        candidate_source_gained=len(plan_b.keys()-plan_a.keys()),candidate_source_lost=len(plan_a.keys()-plan_b.keys()),
        lost_source_keys=sorted(plan_a.keys()-plan_b.keys()),legacy_boolean_changes=legacy,
        reusable_full_batches=len(old_full),changed_reusable_full_batches=changed_full,
        path_clearance_checked=False,crossing_authorized=False,
        scope='Slowed local replay availability and sampled detector latency; not hardware throughput, whole-body clearance or measured flight speed.')
    (args.candidate/'scan_schedule_comparison.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))


if __name__=='__main__': main()
