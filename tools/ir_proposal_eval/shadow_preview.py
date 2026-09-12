"""Replay-only supplemental preview export. No ROS publisher or control output."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
from grid_evidence_io import load_verified_grid_evidence
from supplemental_audit import audit

def strong_circle(o):
    try:
        return (o["kind"] == "circle" and not o["partial"] and
                o.get("has_consistent_angular_radius") in (True, 1) and
                math.isfinite(o["radius"]) and o["radius"] > 0 and
                math.isfinite(o["quality"]) and .6 <= o["quality"] <= 1. and
                len(o["normal"]) == 3 and all(math.isfinite(v) for v in o["normal"]) and
                abs(math.hypot(*o["normal"])-1.) <= 1e-6)
    except (KeyError,TypeError,ValueError,OverflowError):
        return False

def shadow_frames(replay,pair_manifest):
    if replay.get("registration_verified") is not True:
        raise ValueError("shadow export requires independently checked pixel-grid evidence")
    evidence_hash = replay.get("registration_evidence_sha256","")
    if len(evidence_hash)!=64 or any(c not in "0123456789abcdef" for c in evidence_hash):
        raise ValueError("missing calibration provenance")
    pairs = {p["id"]:p for p in pair_manifest["pairs"]}
    if len(pairs)!=len(pair_manifest["pairs"]):raise ValueError("duplicate pair identity")
    audited = audit(replay)
    output=[]
    for frame,checked in zip(replay["frames"],audited["frames"]):
        sample=frame["source_sample_index"]
        if sample not in pairs:raise ValueError("missing source pair")
        pair=pairs[sample]
        if (pair.get("depth_frame_id") != "camera_depth_optical_frame" or
            any(type(pair.get(k)) is not int or pair[k]<0 for k in ["ir_source_ns","depth_source_ns"]) or
            abs(pair["ir_source_ns"]-pair["depth_source_ns"]) >= 1_000_000):
            raise ValueError("invalid source time or frame")
        fits={(roi["candidate_index"],i):o for roi in frame["roi_results"] for i,o in enumerate(roi["obstacles"])}
        candidates=[]
        for record in checked["records"]:
            key=(record["candidate_index"],record["fit_index"])
            o=fits[key]
            if record["label"]!="novel_unverified" or not strong_circle(o):continue
            candidates.append(dict(candidate_index=key[0],fit_index=key[1],geometry=copy.deepcopy(o)))
        # Stable confidence ranking within one shape. This only removes nearby
        # local aliases; it does not pick the mission target among different gates.
        candidates.sort(key=lambda c:-c["geometry"]["quality"])
        distinct=[]
        for candidate in candidates:
            if any(math.dist(candidate["geometry"]["center"],old["geometry"]["center"])<=.25 for old in distinct):continue
            distinct.append(candidate)
        output.append(dict(source_sample_index=sample,source_camera_ns=pair["ir_source_ns"],
            depth_source_ns=pair["depth_source_ns"],frame_id=pair["depth_frame_id"],
            registration_evidence_sha256=evidence_hash,control_authority="none",
            purpose="next_gate_preview_evidence",target_epoch=None,target_identity=None,
            baseline_obstacles=copy.deepcopy(frame["baseline_obstacles"]),
            supplemental_candidates=distinct,ambiguous_supplemental=len(distinct)>1))
    return output

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replay",type=Path);parser.add_argument("pairs",type=Path)
    parser.add_argument("grid_evidence",type=Path);parser.add_argument("output",type=Path)
    args=parser.parse_args()
    load_verified_grid_evidence(args.grid_evidence)
    replay=json.loads(args.replay.read_text())
    if replay.get("registration_evidence_sha256")!=hashlib.sha256(args.grid_evidence.read_bytes()).hexdigest():
        raise ValueError("replay belongs to different calibration evidence")
    if replay.get("source_pair_manifest_sha256")!=hashlib.sha256(args.pairs.read_bytes()).hexdigest():
        raise ValueError("replay belongs to a different source-pair manifest")
    result=shadow_frames(replay,json.loads(args.pairs.read_text()))
    args.output.write_text("".join(json.dumps(row,allow_nan=False)+"\n" for row in result))
    print(json.dumps(dict(frames=len(result),supplemental_frames=sum(bool(r["supplemental_candidates"]) for r in result),
                         supplemental_fits=sum(len(r["supplemental_candidates"]) for r in result),control_authority="none")))

if __name__ == "__main__":main()
