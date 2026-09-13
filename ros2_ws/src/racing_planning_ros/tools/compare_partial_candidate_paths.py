"""Compare whole candidate splines after restoring discarded partial targets.

Re-solves the production backend and requires reproduction of each old curve.
Publication seams are forecast-vs-next-observation differences, not flight seams.
"""
import argparse
import copy
import json
from pathlib import Path

import numpy as np
from numpy.polynomial import polynomial as poly

from audit_candidate_dynamics import reconstruct_pieces, piece_dynamics, statistics
from audit_partial_target_retention import point, rotation, audit
from retime_candidates import request_from_message, solve_requests


def metrics(samples, durations):
    pieces = reconstruct_pieces(samples, durations)
    dynamics = [piece_dynamics(c, t) for c, t in zip(pieces, durations)]
    speed, jerk_energy, length = [], 0., 0.
    nodes, weights = np.polynomial.legendre.leggauss(48)
    u = (nodes + 1) / 2
    for c, t in zip(pieces, durations):
        v = poly.polyval(u, poly.polyder(c, 1, axis=0)).T / t
        j = poly.polyder(c, 3, axis=0) / t**3
        energy = sum((poly.polyint(poly.polymul(axis, axis)) for axis in j.T),
                     start=np.zeros(6))
        jerk_energy += t * (poly.polyval(1, energy) - poly.polyval(0, energy))
        speed.extend(np.linalg.norm(v, axis=1))
        length += t * np.dot(weights / 2, np.linalg.norm(v, axis=1))
    knots = [float(np.linalg.norm(poly.polyval(1, poly.polyder(c, 1, axis=0)) / t))
             for c, t in zip(pieces[:-1], durations[:-1])]
    return dict(length_m=float(length), sampled_max_speed_m_s=float(max(speed)),
        peak_acceleration_m_s2=max(d["maximum_acceleration_m_s2"] for d in dynamics),
        peak_acceleration_in_stopping_piece=dynamics[-1]["maximum_acceleration_m_s2"] >=
            max(d["maximum_acceleration_m_s2"] for d in dynamics)-1e-8,
        integrated_squared_jerk=float(jerk_energy), crossing_speeds_m_s=knots), pieces


def timestamp(message):
    h = message["header"]["stamp"]
    return h["sec"] + h["nanosec"] * 1e-9


def compare(shadows, binary):
    source_audit=audit(shadows)  # Validate restored targets and exact partial polygon mapping.
    entries = [(receipt, m) for receipt, m in json.loads(shadows.read_text()) if m["status"] == 1]
    requests, variants = [], []
    for receipt, m in entries:
        old = request_from_message(m)
        new = copy.deepcopy(old)
        changed = False
        for i, g in enumerate(m["planned_gates"]):
            if (g["shape"], g["source_mask"]) != (1, 2):
                continue  # Old same-image merged full geometry cannot be recovered.
            a = m["source_assessment"]
            new["waypoints"][i] = (point(g["plane_pose"]["position"]) +
                rotation(g["plane_pose"]) @ rotation(a["plane_pose"]).T @
                (point(a["target_point"]) - point(a["plane_pose"]["position"]))).tolist()
            changed = True
        if changed:
            # The online builder preserves the final normal stop offset.
            new["waypoints"][-1] = (np.array(old["waypoints"][-1]) +
                np.array(new["waypoints"][-2]) - np.array(old["waypoints"][-2])).tolist()
            previous = np.array(new["start"])
            # Verified below against old distances: this dataset's nominal speed is 1 m/s.
            for i, p in enumerate(new["waypoints"]):
                new["durations"][i] = float(np.clip(np.linalg.norm(np.array(p)-previous), .25, 3.))
                previous = np.array(p)
        previous = np.array(old["start"])
        for p, duration in zip(old["waypoints"], old["durations"]):
            expected = float(np.clip(np.linalg.norm(np.array(p)-previous), .25, 3.))
            if abs(expected-duration) > 1e-6:
                raise ValueError("recorded timing differs from 1 m/s profile")
            previous = np.array(p)
        requests.extend((old, new))
        variants.append(changed)
    solved = solve_requests(binary, requests)
    rows, previous, seams = [], None, []
    reproduction = 0.
    for index, ((receipt, m), changed) in enumerate(zip(entries, variants)):
        pair, curves = {}, {}
        for k, name in enumerate(("old", "restored")):
            result = solved[2*index+k]
            if result is None:
                raise ValueError("backend rejected comparison candidate")
            request = requests[2*index+k]
            pair[name], curves[name] = metrics(result["samples"], request["durations"])
            if name == "old":
                error = float(np.max(np.linalg.norm(np.array(result["samples"]) -
                    np.array([point(p) for p in m["trajectory_samples"]]), axis=1)))
                reproduction = max(reproduction, error)
                if error > 1e-6:
                    raise ValueError("old curve was not reproduced")
        row = dict(frame=m["source_frame_index"], epoch=m["target_epoch"],
            gate_count=len(m["planned_gates"]), changed=changed, **pair)
        rows.append(row)
        if previous is not None:
            pm, pc, pr = previous
            dt = timestamp(m)-timestamp(pm)
            if (0 < dt <= .2 and m["target_epoch"] == pm["target_epoch"] and
                    m["target_id"] == pm["target_id"] and dt < min(pr[0]["durations"][0], pr[1]["durations"][0])):
                seam = {}
                for k, name in enumerate(("old", "restored")):
                    c, t = pc[name][0], pr[k]["durations"][0]
                    predicted = poly.polyval(dt/t, c)
                    velocity = poly.polyval(dt/t, poly.polyder(c, 1, axis=0))/t
                    seam[name] = dict(position_gap_m=float(np.linalg.norm(predicted-requests[2*index]["start"])),
                        velocity_gap_m_s=float(np.linalg.norm(velocity-requests[2*index]["velocity"])))
                seams.append(seam)
        previous = m, curves, requests[2*index:2*index+2]
    changed_rows = [r for r in rows if r["changed"]]
    summary = {}
    for name in ("old", "restored"):
        summary[name] = {key: statistics([r[name][key] for r in changed_rows]) for key in
            ("length_m", "sampled_max_speed_m_s", "peak_acceleration_m_s2", "integrated_squared_jerk")}
        summary[name]["crossing_speed_m_s"] = statistics([v for r in changed_rows for v in r[name]["crossing_speeds_m_s"]])
        summary[name]["peak_acceleration_in_stopping_piece_count"] = sum(r[name]["peak_acceleration_in_stopping_piece"] for r in changed_rows)
        summary[name]["publication_seams"] = {key: statistics([s[name][key] for s in seams])
            for key in ("position_gap_m", "velocity_gap_m_s")}
    return dict(input_sha256=source_audit["input_sha256"], candidate_publications=len(rows), changed_publications=len(changed_rows),
        reproduced_curve_max_error_m=reproduction, multi_gate_publications=sum(r["gate_count"]>1 for r in rows),
        same_target_publication_seams=len(seams), summary=summary,
        jerk_decreased=sum(r["restored"]["integrated_squared_jerk"]<r["old"]["integrated_squared_jerk"] for r in changed_rows),
        paired_jerk_change_percent=statistics([100*(r["restored"]["integrated_squared_jerk"]/r["old"]["integrated_squared_jerk"]-1) for r in changed_rows]),
        rows=rows, scope="Same-source whole MINCO re-solves; geometric/dynamic comparison only. Publication seams are not executed flight handoffs.",
        flight_validated=False, crossing_authorized=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("shadows", type=Path)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = compare(args.shadows, args.binary)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "rows"}, indent=2))
