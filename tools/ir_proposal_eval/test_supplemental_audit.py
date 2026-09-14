"""Unit tests for supplemental_audit.py (Python standard library only)."""

import copy, unittest

import supplemental_audit as audit


def fit(kind, center, partial=0):
    return {"kind": kind, "center": list(center), "partial": partial, "normal": [0.0, 0.0, -1.0],
            "width": 1.0, "height": 1.0, "radius": 0.0, "quality": 0.5}


def frame(sample, baseline, rois):
    return {"source_sample_index": sample, "processing_ordinal": sample, "reject": "none",
            "baseline_obstacles": baseline, "roi_results": [
                {"candidate_index": candidate, "roi": [0, 0, 10, 10], "exploration": 0, "obstacles": obstacles}
                for candidate, obstacles in rois]}


def document(*frames):
    return {"geometry_shape_arbitration": 1, "offline_only": 1, "frames": list(frames)}


def records(result, sample=0):
    return [f for f in result["frames"] if f["source_sample_index"] == sample][0]["records"]


class ClassificationTest(unittest.TestCase):
    def test_same_kind_nearby_is_duplicate(self):
        doc = document(frame(0, [fit("square", (0.0, 0.0, 1.5))], [(3, [fit("square", (0.05, 0.0, 1.5), 1)])]))
        record = records(audit.audit(doc))[0]
        self.assertEqual((record["label"], record["matched_radius_m"]), ("duplicate", 0.15))
        self.assertEqual(record["per_radius"][0]["same_m"], 0.05)

    def test_opposite_kind_nearby_is_shape_conflict(self):
        doc = document(frame(0, [fit("square", (0.0, 0.0, 1.5))], [(0, [fit("circle", (0.0, 0.1, 1.5))])]))
        record = records(audit.audit(doc))[0]
        self.assertEqual((record["label"], record["matched_radius_m"]), ("shape_conflict", 0.15))
        self.assertAlmostEqual(record["per_radius"][0]["other_m"], 0.1)
        self.assertIsNone(record["per_radius"][0]["same_m"])

    def test_depth_separated_aligned_gates_are_novel(self):
        doc = document(frame(0, [fit("square", (0.0, 0.0, 1.5))], [(1, [fit("square", (0.0, 0.0, 2.1))])]))
        record = records(audit.audit(doc))[0]
        self.assertEqual((record["label"], record["matched_radius_m"]), ("novel_unverified", None))
        self.assertEqual([e["label"] for e in record["per_radius"]], ["novel_unverified"] * 3)
        self.assertAlmostEqual(record["per_radius"][0]["same_m"], 0.6)

    def test_aligned_depth_offset_tracks_radius_sensitivity(self):
        doc = document(frame(0, [fit("square", (0.0, 0.0, 1.5))], [(1, [fit("square", (0.0, 0.0, 1.7))])]))
        record = records(audit.audit(doc))[0]
        self.assertEqual([e["label"] for e in record["per_radius"]],
                         ["novel_unverified", "duplicate", "duplicate"])
        self.assertEqual((record["label"], record["matched_radius_m"]), ("duplicate", 0.25))

    def test_boundary_distance_is_inclusive(self):
        baseline = [fit("circle", (0.0, 0.0, 1.5))]
        inside = document(frame(0, baseline, [(0, [fit("circle", (0.25, 0.0, 1.5))])]))
        outside = document(frame(0, baseline, [(0, [fit("circle", (0.2500001, 0.0, 1.5))])]))
        record = records(audit.audit(inside))[0]
        self.assertEqual(record["per_radius"][1]["same_m"], 0.25)
        self.assertEqual(record["per_radius"][1]["label"], "duplicate")
        self.assertEqual([e["label"] for e in records(audit.audit(outside))[0]["per_radius"]],
                         ["novel_unverified", "novel_unverified", "duplicate"])

    def test_conflict_priority_beats_closer_duplicate(self):
        baseline = [fit("square", (0.1, 0.0, 1.5)), fit("circle", (0.3, 0.0, 1.5))]
        doc = document(frame(20, baseline, [(0, [fit("square", (0.0, 0.0, 1.5), 1)])]))
        record = records(audit.audit(doc), sample=20)[0]
        self.assertEqual([e["label"] for e in record["per_radius"]],
                         ["duplicate", "duplicate", "shape_conflict"])
        self.assertEqual((record["label"], record["matched_radius_m"]), ("shape_conflict", 0.35))

    def test_empty_baseline_leaves_every_fit_novel(self):
        doc = document(frame(0, [], [(0, [fit("square", (0.0, 0.0, 1.5))]),
                                     (2, [fit("circle", (1.0, 1.0, 2.0))])]))
        result = audit.audit(doc)
        self.assertEqual([r["label"] for r in records(result)], ["novel_unverified"] * 2)
        self.assertEqual(result["summary"]["baseline"]["raw"], 0)


class InputContractTest(unittest.TestCase):
    def test_non_finite_center_is_rejected(self):
        for bad in (float("nan"), float("inf"), float("-inf")):
            with self.subTest(bad=bad):
                doc = document(frame(0, [fit("square", (0.0, 0.0, 1.5))], [(0, [fit("square", (0.0, bad, 1.5))])]))
                with self.assertRaises(audit.AuditInputError):
                    audit.audit(doc)

    def test_invalid_structure_and_kind_are_rejected(self):
        cases = {
            "unsupported_kind": document(frame(0, [fit("triangle", (0.0, 0.0, 1.5))], [])),
            "missing_baseline": {"frames": [{"source_sample_index": 0, "roi_results": []}]},
            "null_baseline": {"frames": [{"source_sample_index": 0, "baseline_obstacles": None, "roi_results": []}]},
            "string_sample_index": {"frames": [{"source_sample_index": "0", "baseline_obstacles": [], "roi_results": []}]},
            "no_frames": {}, "empty_frames": {"frames": []}, "list_document": [1, 2],
        }
        for name, bad in cases.items():
            with self.subTest(case=name):
                with self.assertRaises(audit.AuditInputError):
                    audit.audit(bad)

    def test_thresholds_must_be_positive_and_finite(self):
        for bad in (0.0, -0.15, float("nan"), float("inf"), "abc"):
            with self.subTest(bad=bad):
                with self.assertRaises(audit.AuditInputError):
                    audit.thresholds([0.15, bad])
        self.assertEqual(audit.thresholds("0.35, 0.15"), (0.15, 0.35))


class PreservationAndProvenanceTest(unittest.TestCase):
    def test_baseline_is_not_mutated_by_auditing(self):
        doc = document(frame(20, [fit("square", (0.0, 0.0, 1.5), 1)], [(0, [fit("circle", (0.01, 0.0, 1.5))])]))
        before = copy.deepcopy(doc)
        first, second = audit.audit(doc), audit.audit(doc)
        self.assertEqual(doc, before)
        self.assertEqual(first, second)
        self.assertEqual((first["frames"][0]["baseline_digest"], first["frames"][0]["baseline_count"],
                          first["frames"][0]["baseline_partial"]),
                         (second["frames"][0]["baseline_digest"], 1, 1))

    def test_provenance_echoes_sample_and_candidate(self):
        doc = document(frame(20, [fit("square", (0.0, 0.0, 1.5))],
                             [(4, [fit("circle", (0.02, 0.0, 1.5))]),
                              (7, [fit("square", (3.0, 0.0, 9.0), 1)])]))
        result = audit.audit(doc, samples=[20, 260])
        recs = records(result, 20)
        self.assertEqual([(r["source_sample_index"], r["candidate_index"], r["source_kind"]) for r in recs],
                         [(20, 4, "circle"), (20, 7, "square")])
        self.assertEqual((result["source_frames_total"], result["radii_m"], result["verification"]),
                         (1, [0.15, 0.25, 0.35], audit.VERIFICATION))
        self.assertEqual([r["label"] for r in recs], ["shape_conflict", "novel_unverified"])
        self.assertFalse({"accepted", "safe", "confirmed"} & {r["label"] for r in recs})

    def test_counts_split_partial_nonpartial_and_source_kind(self):
        doc = document(
            frame(0, [fit("square", (0.0, 0.0, 1.5))], [(0, [fit("square", (0.02, 0.0, 1.5), 1)])]),
            frame(10, [fit("circle", (0.0, 0.0, 1.5))], [(0, [fit("circle", (0.5, 0.0, 1.5))]),
                                                          (1, [fit("square", (0.0, 0.3, 1.5))])]))
        summary = audit.audit(doc)["summary"]
        duplicate, conflict, novel = (summary["roi_fits"][key]
                                      for key in ("duplicate", "shape_conflict", "novel_unverified"))
        self.assertEqual((duplicate["raw"], duplicate["partial"]["raw"], duplicate["by_kind"]["square"]["raw"]),
                         (1, 1, 1))
        self.assertEqual((conflict["raw"], conflict["frames"]), (1, 1))
        self.assertEqual((novel["raw"], novel["nonpartial"]["raw"], novel["by_kind"]["circle"]["raw"]), (1, 1, 1))
        self.assertEqual(summary["baseline"]["raw"], 2)



class ParentReviewTest(unittest.TestCase):
    def test_reports_independent_radius_summaries(self):
        data = document(frame(0,[fit("square",(0,0,1.5))],
                              [(0,[fit("circle",(.2,0,1.5))])]))
        summaries = audit.audit(data)["per_radius_summary"]
        self.assertEqual(summaries[0]["summary"]["roi_fits"]["novel_unverified"]["raw"],1)
        self.assertEqual(summaries[1]["summary"]["roi_fits"]["shape_conflict"]["raw"],1)
        self.assertEqual(summaries[2]["summary"]["roi_fits"]["shape_conflict"]["raw"],1)

    def test_rejects_ambiguous_partial_fields(self):
        for value in [None,"0",2,[],{}]:
            with self.subTest(value=value):
                data = document(frame(0,[],[(0,[fit("circle",(0,0,2),value)])]))
                with self.assertRaises(audit.AuditInputError): audit.audit(data)

    def test_large_finite_coordinates_do_not_overflow_square_distance(self):
        data = document(frame(0,[fit("square",(1e200,0,0))],
                              [(0,[fit("circle",(0,0,0))])]))
        self.assertEqual(records(audit.audit(data))[0]["label"],"novel_unverified")

if __name__ == "__main__": unittest.main(verbosity=2)
