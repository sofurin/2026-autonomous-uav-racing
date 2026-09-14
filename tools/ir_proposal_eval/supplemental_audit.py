"""Independent standard-library audit of offline IR ROI fits vs the immutable full-frame baseline.
Per ROI fit, Euclidean optical-frame center distance to each baseline fit: same-kind within a
radius -> "duplicate"; opposite-kind within a radius -> "shape_conflict"; otherwise ->
"novel_unverified". Any shape conflict outranks any duplicate, including across radii. Radii
0.15/0.25/0.35 m are a sensitivity sweep only: no registration, calibration, or physical
guarantee; "novel_unverified" never means accepted, safe, confirmed, or deployable.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys

KINDS = ("square", "circle")
DEFAULT_RADII_M = (0.15, 0.25, 0.35)
LABELS = ("shape_conflict", "duplicate", "novel_unverified")
VERIFICATION = "unverified_evidence_only"
CAVEAT = ("Center-distance proximity is supplemental evidence, not verification. Radii are a sensitivity "
          "sweep without physical guarantee: a novel_unverified fit is not accepted, safe, or confirmed.")


class AuditInputError(ValueError):
    """Raised when a replay document violates the audit input contract."""

def _require(condition, message):
    if not condition:
        raise AuditInputError(message)

def _number(value, what):
    _require(not isinstance(value, bool) and isinstance(value, (int, float)), f"{what}: expected a number, got {value!r}")
    _require(math.isfinite(value), f"{what}: expected a finite number, got {value!r}")
    return float(value)

def _index(value, what):
    _require(not isinstance(value, bool) and isinstance(value, int), f"{what}: expected an integer, got {value!r}")
    return value

def _obstacle(raw, what):
    _require(isinstance(raw, dict), f"{what}: expected an object")
    kind, center = raw.get("kind"), raw.get("center")
    _require(kind in KINDS, f"{what}.kind: unsupported kind {kind!r}; supported: {KINDS}")
    _require(isinstance(center, (list, tuple)) and len(center) == 3, f"{what}.center: expected three finite numbers")
    partial = raw.get("partial")
    _require(isinstance(partial, (bool, int)) and partial in (0, 1), f"{what}.partial: expected boolean or 0/1")
    return {"kind": kind, "partial": int(partial),
            "center": tuple(_number(c, f"{what}.center[{i}]") for i, c in enumerate(center))}

def thresholds(radii):
    """Validate distance radii (metres) and return them ascending."""
    if isinstance(radii, (str, bytes)):
        try:
            radii = [float(p) for p in str(radii).replace(";", ",").split(",") if p.strip()]
        except ValueError:
            raise AuditInputError(f"thresholds: unparseable radii {radii!r}") from None
    _require(isinstance(radii, (list, tuple)) and len(radii) > 0,
             "thresholds: at least one positive radius is required")
    values = [_number(r, f"threshold[{i}]") for i, r in enumerate(radii)]
    _require(all(v > 0.0 for v in values), f"thresholds: radii must be positive, got {values!r}")
    _require(len(set(values)) == len(values), "thresholds: duplicate radii are not allowed")
    return tuple(sorted(values))

def classify(center, kind, baseline, radii):
    """Euclidean center distance per radius, plus the overall label and smallest triggering radius."""
    dist = lambda other: math.dist(center, other)
    per_radius = []
    for radius in radii:
        same = [dist(b["center"]) for b in baseline if b["kind"] == kind]
        other = [dist(b["center"]) for b in baseline if b["kind"] != kind]
        near_same, near_other = (min(same) if same else None), (min(other) if other else None)
        label = ("shape_conflict" if near_other is not None and near_other <= radius else
                 "duplicate" if near_same is not None and near_same <= radius else "novel_unverified")
        per_radius.append({"radius_m": radius, "label": label, "same_m": near_same, "other_m": near_other})
    for wanted in ("shape_conflict", "duplicate"):
        for entry in per_radius:
            if entry["label"] == wanted:
                return per_radius, wanted, entry["radius_m"]
    return per_radius, "novel_unverified", None

def _digest(baseline):
    canonical = json.dumps(sorted([b["kind"], list(b["center"]), b["partial"]] for b in baseline),
                           separators=(",", ":"))
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()[:16]

def audit_frame(frame, radii, position):
    what = f"frames[{position}]"
    _require(isinstance(frame, dict), f"{what}: expected an object")
    sample = _index(frame.get("source_sample_index"), f"{what}.source_sample_index")
    raw_baseline, raw_rois = frame.get("baseline_obstacles"), frame.get("roi_results")
    _require(isinstance(raw_baseline, list), f"{what}.baseline_obstacles: expected a list")
    _require(isinstance(raw_rois, list), f"{what}.roi_results: expected a list")
    baseline = [_obstacle(o, f"{what}.baseline_obstacles[{j}]") for j, o in enumerate(raw_baseline)]
    records = []
    for roi_position, roi in enumerate(raw_rois):
        roi_what = f"{what}.roi_results[{roi_position}]"
        _require(isinstance(roi, dict), f"{roi_what}: expected an object")
        candidate = _index(roi.get("candidate_index"), f"{roi_what}.candidate_index")
        obstacles = roi.get("obstacles")
        _require(isinstance(obstacles, list), f"{roi_what}.obstacles: expected a list")
        for fit_position, raw_fit in enumerate(obstacles):
            fit = _obstacle(raw_fit, f"{roi_what}.obstacles[{fit_position}]")
            per_radius, label, radius = classify(fit["center"], fit["kind"], baseline, radii)
            records.append({"source_sample_index": sample, "candidate_index": candidate,
                            "fit_index": fit_position, "source_kind": fit["kind"],
                            "partial": fit["partial"], "center": list(fit["center"]),
                            "label": label, "matched_radius_m": radius, "per_radius": per_radius})
    return {"source_sample_index": sample, "baseline_count": len(baseline), "baseline_digest": _digest(baseline),
            "baseline_by_kind": {k: sum(1 for b in baseline if b["kind"] == k) for k in KINDS},
            "baseline_partial": sum(b["partial"] for b in baseline), "records": records}

def _bucket(records):
    """Raw and frame counts for one label, split by partial/nonpartial and source kind."""
    count = lambda subset: len({r["source_sample_index"] for r in subset})
    keep = lambda predicate: [r for r in records if predicate(r)]
    partial, nonpartial = keep(lambda r: r["partial"]), keep(lambda r: not r["partial"])
    return {"raw": len(records), "frames": count(records),
            "partial": {"raw": len(partial), "frames": count(partial)},
            "nonpartial": {"raw": len(nonpartial), "frames": count(nonpartial)},
            "by_kind": {k: {"raw": len(keep(lambda r: r["source_kind"] == k)),
                            "frames": count(keep(lambda r: r["source_kind"] == k))} for k in KINDS}}

def summarize(frames):
    records = [r for f in frames for r in f["records"]]
    base = {k: [f["baseline_by_kind"][k] for f in frames] for k in KINDS}
    return {"roi_fits": {label: _bucket([r for r in records if r["label"] == label]) for label in LABELS},
            "baseline": {"raw": sum(f["baseline_count"] for f in frames),
                         "frames": sum(1 for f in frames if f["baseline_count"]),
                         "partial": sum(f["baseline_partial"] for f in frames),
                         "by_kind": {k: {"raw": sum(base[k]),
                                         "frames": sum(1 for n in base[k] if n)} for k in KINDS}}}

def audit(document, radii=DEFAULT_RADII_M, samples=None):
    """Audit a parsed replay document in place-free fashion; returns a JSON-able result."""
    _require(isinstance(document, dict), "document: expected a JSON object")
    frames = document.get("frames")
    _require(isinstance(frames, list) and len(frames) > 0, "document.frames: expected a non-empty list")
    radii = thresholds(radii)
    keep = None if samples is None else {_index(s, "samples") for s in samples}
    selected = [audit_frame(frame, radii, i) for i, frame in enumerate(frames)]
    if keep is not None:
        selected = [f for f in selected if f["source_sample_index"] in keep]
    independent_summaries = []
    for i, radius in enumerate(radii):
        per_frame = [{**f, "records": [{**r, "label": r["per_radius"][i]["label"]}
                                       for r in f["records"]]} for f in selected]
        independent_summaries.append({"radius_m": radius, "summary": summarize(per_frame)})
    return {"schema": "supplemental_roi_audit/1",
            "summary_scope": "conflict-first union across radii; use per_radius_summary for sensitivity",
            "per_radius_summary": independent_summaries, "verification": VERIFICATION, "caveat": CAVEAT,
            "radii_m": list(radii), "source_frames_total": len(frames), "frames": selected,
            "summary": summarize(selected)}

def render(result):
    """Compact text view: aggregate counts, then one line per retained ROI fit."""
    summary, base = result["summary"], result["summary"]["baseline"]
    lines = ["radii_m=%s verification=%s frames=%d/%d baseline raw=%d frames=%d partial=%d" % (
        result["radii_m"], result["verification"], len(result["frames"]), result["source_frames_total"],
        base["raw"], base["frames"], base["partial"])]
    for label in LABELS:
        b = summary["roi_fits"][label]
        lines.append("%s raw=%d frames=%d partial=%d nonpartial=%d square=%d circle=%d" % (
            label, b["raw"], b["frames"], b["partial"]["raw"], b["nonpartial"]["raw"],
            b["by_kind"]["square"]["raw"], b["by_kind"]["circle"]["raw"]))
    lines += ["s=%d c=%d f=%d %s %s -> %s@%s" % (r["source_sample_index"], r["candidate_index"],
        r["fit_index"], r["source_kind"], "partial" if r["partial"] else "nonpartial", r["label"],
        r["matched_radius_m"]) for f in result["frames"] for r in f["records"]]
    lines.append("Independent radius summaries:")
    for group in result["per_radius_summary"]:
        lines.append("r=%s %s" % (group["radius_m"],
            {k: {"raw":v["raw"], "frames":v["frames"]} for k,v in group["summary"]["roi_fits"].items()}))
    lines.append(result["summary_scope"])
    lines.append(result["caveat"])
    return "\n".join(lines)

def main(argv=None):
    parser = argparse.ArgumentParser(description="Independent standard-library ROI-fit audit.")
    parser.add_argument("replay_json", help="e.g. analysis_outputs/replay_arbitrated.json")
    parser.add_argument("--radii", default=",".join(str(r) for r in DEFAULT_RADII_M))
    parser.add_argument("--samples", default=None, help="comma-separated source_sample_index filter")
    parser.add_argument("--json", action="store_true", help="emit the full result as JSON")
    args = parser.parse_args(argv)
    try:
        samples = None if args.samples is None else [int(p) for p in args.samples.split(",") if p.strip()]
        with open(args.replay_json, encoding="utf-8") as handle: document = json.load(handle)
        result = audit(document, args.radii, samples)
    except (AuditInputError, OSError, ValueError) as error:
        print(f"rejected: {error}", file=sys.stderr)
        return 2
    print(json.dumps(result, indent=2) if args.json else render(result))
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
