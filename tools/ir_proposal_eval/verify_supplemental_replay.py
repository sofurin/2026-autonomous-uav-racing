#!/usr/bin/env python3
"""Cross-check exported C++ association labels with the independent Python audit."""
import argparse
import hashlib
import json
from pathlib import Path
import supplemental_audit

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("replay",type=Path)
parser.add_argument("output",type=Path)
args = parser.parse_args()
source = json.loads(args.replay.read_text())
result = supplemental_audit.audit(source)
cpp = {}
for frame in source["frames"]:
    for roi in frame["roi_results"]:
        for index,fit in enumerate(roi["obstacles"]):
            for entry in fit["baseline_associations"]:
                key = (frame["source_sample_index"],roi["candidate_index"],index,entry["radius_m"])
                if key in cpp: raise ValueError("duplicate exported provenance")
                cpp[key] = entry["status"]
compared = 0
for frame in result["frames"]:
    for fit in frame["records"]:
        for entry in fit["per_radius"]:
            key = (fit["source_sample_index"],fit["candidate_index"],fit["fit_index"],entry["radius_m"])
            if cpp[key] != entry["label"]: raise ValueError(f"C++/Python mismatch: {key}")
            compared += 1
if compared != len(cpp): raise ValueError("missing per-fit comparison")

def strong_circle(fit):
    return fit["kind"] == "circle" and not fit["partial"] and fit["has_consistent_angular_radius"] == 1

# This means extra measured shape evidence, not known target identity or clearance.
novel = {}
for radius in result["radii_m"]:
    novel[radius] = sorted({f["source_sample_index"] for f in source["frames"]
        for roi in f["roi_results"] for fit in roi["obstacles"]
        if strong_circle(fit) and any(a["radius_m"] == radius and a["status"] == "novel_unverified"
                                     for a in fit["baseline_associations"])})
frames = source["frames"]
base_ids = {f["source_sample_index"] for f in frames if any(strong_circle(o) for o in f["baseline_obstacles"])}
roi_ids = {f["source_sample_index"] for f in frames for roi in f["roi_results"] if any(strong_circle(o) for o in roi["obstacles"])}
stamps = {f["source_sample_index"]:f["ir_relative_source_s"] for f in frames}
combined_ids = base_ids | set.intersection(*(set(ids) for ids in novel.values()))
def terminal_run_start(ids):
    if not ids or max(stamps) not in ids: return None
    start = max(stamps)
    while start-1 in ids: start -= 1
    return start
base_start, combined_start = terminal_run_start(base_ids),terminal_run_start(combined_ids)
summary = {"offline_only":True,"pixel_registration_verified":source.get("registration_verified") is True,
    "registration_basis":source.get("registration_basis","explicit equal-pixel-grid assumption"),
    "registration_evidence_sha256":source.get("registration_evidence_sha256"),
    "scope":"geometry evidence only; no accepted target or flight speed measurement",
    "source_sha256":hashlib.sha256(args.replay.read_bytes()).hexdigest(),
    "source_frames":len(frames),"matched_cpp_python_decisions":compared,
    "per_radius_summary":result["per_radius_summary"],
    "novel_independent_circle_sample_ids":novel,
    "baseline_independent_circle_frames":len(base_ids),
    "combined_independent_circle_frames":len(combined_ids),
    "first_baseline_circle_index":min(base_ids) if base_ids else None,
    "first_roi_circle_index":min(roi_ids) if roi_ids else None,
    "first_shape_evidence_lead_s":stamps[min(base_ids)]-stamps[min(roi_ids)] if base_ids and roi_ids else None,
    "terminal_baseline_run_start_index":base_start,"terminal_combined_run_start_index":combined_start,
    "terminal_continuous_evidence_lead_s":stamps[base_start]-stamps[combined_start] if base_start is not None and combined_start is not None else None}
args.output.write_text(json.dumps(summary,indent=2)+"\n")
print(json.dumps({k:v for k,v in summary.items() if k != "per_radius_summary"},indent=2))
