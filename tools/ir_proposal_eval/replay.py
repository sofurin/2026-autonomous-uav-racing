#!/usr/bin/env python3
"""Create source-relative timestamps without rounding nanoseconds before subtraction."""
import argparse
import json
import hashlib
from pathlib import Path
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("binary", type=Path)
parser.add_argument("frames", type=Path)
parser.add_argument("output", type=Path)
calibration = parser.add_mutually_exclusive_group()
calibration.add_argument("--grid-evidence", type=Path)
calibration.add_argument("--assume-equal-pixel-grid", action="store_true",
                    help="Conditional analysis only; does not verify registration")
parser.add_argument("--arbitrate-shapes", action="store_true")
args = parser.parse_args()
verified_evidence = None
if args.grid_evidence:
    from grid_evidence_io import load_verified_grid_evidence
    verified_evidence = load_verified_grid_evidence(args.grid_evidence)
    # replay.cpp deliberately targets this recorded grid and calibration.
    k = verified_evidence["recorded"]["depth_camera_info"]["intrinsics"]
    expected = [425.87762451171875,425.87762451171875,424.7430114746094,248.15628051757812]
    if any(abs(a-b)>1e-6 for a,b in zip(k,expected)):
        raise ValueError("evidence does not match the replay's recorded calibration")
data = json.loads((args.frames / "pairs.json").read_text())
pairs = data["pairs"]
if not pairs:
    raise ValueError("empty pair manifest")
origin = min(p["ir_source_ns"] for p in pairs)
rows = []
for pair in pairs:
    for key in ("ir", "depth"):
        if Path(pair[key]).name != pair[key] or any(c.isspace() for c in pair[key]):
            raise ValueError("expected plain image filename")
    if abs(pair["ir_source_ns"] - pair["depth_source_ns"]) >= 1_000_000:
        raise ValueError("sample must be source-paired within 1 ms")
    rows.append(f'{pair["id"]} {pair["ir"]} {pair["depth"]} '
                f'{(pair["ir_source_ns"]-origin)/1e9:.9f} '
                f'{(pair["depth_source_ns"]-origin)/1e9:.9f}\n')
(args.frames / "pairs.tsv").write_text("".join(rows))
mode = "assume-equal-pixel-grid" if args.assume_equal_pixel_grid or verified_evidence else "verified-only"
command = [str(args.binary.resolve()), str(args.frames.resolve()), str(args.output.resolve()), mode]
if args.arbitrate_shapes:
    command.append("--arbitrate-shapes")
subprocess.run(command, check=True)
result = json.loads(args.output.read_text())
result["source_pair_manifest_sha256"] = hashlib.sha256((args.frames / "pairs.json").read_bytes()).hexdigest()
if verified_evidence:
    result["registration_verified"] = True
    result["conditional_equal_pixel_grid_assumption"] = False
    result["registration_basis"] = "current SDK calibration, recorded serial/profile/depth CameraInfo, raw artifact verification"
    result["registration_evidence_sha256"] = hashlib.sha256(args.grid_evidence.read_bytes()).hexdigest()
args.output.write_text(json.dumps(result,indent=2)+"\n")
