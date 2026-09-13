"""Reconstruct discarded partial targets from old decoded shadow messages.

Uses the corresponding camera/world partial planes to reconstruct the rigid
transform. Checks the complete polygon mapping before comparing targets.
This is a geometric audit, not a flight replay or a speed/clearance guarantee.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def point(p):
    v = np.array([p[k] for k in "xyz"], dtype=float)
    if not np.all(np.isfinite(v)):
        raise ValueError("nonfinite point")
    return v


def rotation(pose):
    q = np.array([pose["orientation"][k] for k in "xyzw"])
    if not np.all(np.isfinite(q)) or abs(np.linalg.norm(q) - 1) > 1e-6:
        raise ValueError("unit plane quaternion required")
    return Rotation.from_quat(q).as_matrix()


def stats(values):
    return dict(minimum=float(min(values)), median=float(np.median(values)),
                maximum=float(max(values)))


def audit(path):
    rows = []
    for receipt, m in json.loads(path.read_text()):
        if m["status"] != 1:
            continue
        a = m["source_assessment"]
        for g in m["planned_gates"]:
            if (g["shape"], g["source_mask"]) != (1, 2):
                continue
            if (a["status"] != 2 or a["header"]["stamp"] != m["header"]["stamp"]
                    or a["source_frame_index"] != m["source_frame_index"]):
                raise ValueError("matching partial image required")
            world, camera = rotation(g["plane_pose"]), rotation(a["plane_pose"])
            center, origin = point(g["plane_pose"]["position"]), point(a["plane_pose"]["position"])
            transform = world @ camera.T
            polygon = np.array([point(p) for p in g["nominal_region"]])
            source_polygon = np.array([point(p) for p in a["feasible_polygon"]])
            if (polygon.shape != source_polygon.shape or len(polygon) < 3
                    or not np.allclose((source_polygon-origin) @ transform.T + center,
                                       polygon, atol=1e-8, rtol=0)):
                raise ValueError("source/world polygon mismatch")
            restored = center + transform @ (point(a["target_point"]) - origin)
            old, head, normal = point(g["crossing_target"]), point(m["start_position"]), world[:, 2]
            if abs(np.dot(restored-center, normal)) > 1e-8:
                raise ValueError("target outside plane")
            for i, p in enumerate(polygon):
                if np.dot(np.cross(polygon[(i+1) % len(polygon)]-p, restored-p), normal) < -1e-10:
                    raise ValueError("target outside current nominal polygon")
            rows.append(dict(frame=m["source_frame_index"], epoch=m["target_epoch"],
                receipt_s=receipt, target_change_m=float(np.linalg.norm(restored-old)),
                incoming_distance_change_m=float(np.linalg.norm(restored-head)-np.linalg.norm(old-head))))
    if not rows:
        raise ValueError("no partial-only rectangles")
    changes = [r["incoming_distance_change_m"] for r in rows]
    return dict(input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        publications=len(rows), polygon_mapping_and_target_containment_checked=True,
        target_change_m=stats([r["target_change_m"] for r in rows]),
        incoming_distance_change_m=stats(changes),
        shorter=sum(v < -1e-6 for v in changes), longer=sum(v > 1e-6 for v in changes),
        equal=sum(abs(v) <= 1e-6 for v in changes), rows=rows,
        scope="Partial-only rectangles; source/world plane reconstruction, no MINCO regeneration or flight replay.",
        path_clearance_checked=False, flight_speed_improvement_validated=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("shadows", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = audit(args.shadows)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "rows"}, indent=2))
