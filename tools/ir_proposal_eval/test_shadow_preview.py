import copy
import unittest
from shadow_preview import shadow_frames

def obstacle(kind="circle",x=0.,strong=True,quality=.7):
    return dict(kind=kind,center=[x,0.,2.],normal=[0.,0.,-1.],partial=0,
                has_consistent_angular_radius=int(strong),quality=quality,radius=.7)
def source(fits,baseline=None,verified=True):
    return dict(registration_verified=verified,registration_evidence_sha256="a"*64,
                frames=[dict(source_sample_index=0,baseline_obstacles=baseline or [],
                    roi_results=[dict(candidate_index=i,obstacles=[o]) for i,o in enumerate(fits)])])
def pairs():
    return dict(pairs=[dict(id=0,ir_source_ns=1230000000,depth_source_ns=1230000000,
                           depth_frame_id="camera_depth_optical_frame")])

class ShadowPreviewTest(unittest.TestCase):
    def test_requires_verified_registration(self):
        with self.assertRaises(ValueError):shadow_frames(source([obstacle()],verified=False),pairs())
    def test_preserves_full_baseline_and_original_input(self):
        doc=source([obstacle(x=1.)],[obstacle(kind="square")]);before=copy.deepcopy(doc)
        row=shadow_frames(doc,pairs())[0]
        self.assertEqual(doc,before)
        self.assertEqual(row["baseline_obstacles"],before["frames"][0]["baseline_obstacles"])
        self.assertEqual(len(row["supplemental_candidates"]),1)
        self.assertEqual(row["control_authority"],"none")
        self.assertEqual(row["source_camera_ns"],1230000000)
        self.assertIsNone(row["target_epoch"])
    def test_rejects_weak_circle_even_when_novel(self):
        self.assertEqual(shadow_frames(source([obstacle(strong=False)]),pairs())[0]["supplemental_candidates"],[])
    def test_conflict_and_existing_duplicate_are_not_added(self):
        for kind in ["square","circle"]:
            with self.subTest(kind=kind):
                self.assertEqual(shadow_frames(source([obstacle()],[obstacle(kind=kind)]),pairs())[0]["supplemental_candidates"],[])
    def test_collapses_multiple_roi_fits_of_one_gate(self):
        row=shadow_frames(source([obstacle(quality=.65),obstacle(x=.05,quality=.8)]),pairs())[0]
        self.assertEqual(len(row["supplemental_candidates"]),1)
        self.assertEqual(row["supplemental_candidates"][0]["candidate_index"],1)
    def test_separate_depths_remain_distinct_and_explicitly_ambiguous(self):
        farther=obstacle();farther["center"][2]=3.
        row=shadow_frames(source([obstacle(),farther]),pairs())[0]
        self.assertEqual(len(row["supplemental_candidates"]),2)
        self.assertTrue(row["ambiguous_supplemental"])
    def test_invalid_pair_provenance_or_frame_fails(self):
        for mutate in [lambda p:p["pairs"][0].update(depth_frame_id="camera_infra2_optical_frame"),
                       lambda p:p["pairs"][0].update(depth_source_ns=1240000000),
                       lambda p:p["pairs"].clear()]:
            p=pairs();mutate(p)
            with self.assertRaises(ValueError):shadow_frames(source([obstacle()]),p)
    def test_bad_normal_or_quality_cannot_be_a_preview_candidate(self):
        for k,v in [("normal",[0.,0.,0.]),("quality",float("nan")),("quality",.59)]:
            o=obstacle();o[k]=v
            self.assertEqual(shadow_frames(source([o]),pairs())[0]["supplemental_candidates"],[])
