"""Validate the normalized bundle against the captured raw evidence files."""
import json
from pathlib import Path
from build_grid_evidence import build_grid_evidence
from grid_evidence import validate_grid_evidence

def load_verified_grid_evidence(path):
    path = Path(path)
    evidence = json.loads(path.read_text())
    verdict = validate_grid_evidence(evidence)
    if not verdict["valid"]:
        raise ValueError("invalid grid evidence: " + "; ".join(verdict["reasons"]))
    root = path.parent
    rebuilt = build_grid_evidence(root / "current_realsense_calibration.txt",
                                 root / "recorded_realsense_rosout.json",
                                 root / "recorded_camera_metadata.json")
    if rebuilt != evidence:
        raise ValueError("grid bundle differs from raw source evidence or its hashes")
    return evidence
