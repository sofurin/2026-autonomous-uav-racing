"""Unit tests for grid_evidence.validate_grid_evidence (contract only)."""

import operator
import unittest

from grid_evidence import validate_grid_evidence

FX = 425.87762451171875
FY = 425.87762451171875
CX = 424.7430114746094
CY = 248.15628051757812
SERIAL = "F1234567"
SHA = "0123456789abcdef" * 4


def stream(fmt):
    return {"width": 848, "height": 480, "format": fmt, "coeffs": [0.0] * 5,
            "intrinsics": [FX, FY, CX, CY], "distortion_model": "Brown Conrady"}

def bundle():
    """Bundle shaped like real D435 SDK calibration plus recorded ROS info."""
    info = {"width": 848, "height": 480, "frame_id": "camera_depth_optical_frame",
            "intrinsics": [FX, FY, CX, CY], "coeffs": [0.0] * 5,
            "distortion_model": "plumb_bob", "projection": [FX,0.,CX,0.,0.,FY,CY,0.,0.,0.,1.,0.], "rectification": [1, 0, 0, 0, 1, 0, 0, 0, 1]}
    return {
        "current": {"serial": SERIAL, "depth": stream("Z16"), "ir1": stream("Y8"),
                    "depth_to_ir1": {"rotation": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                                     "translation": [0.0, 0.0, 0.0]}},
        "recorded": {"serial": SERIAL, "depth_camera_info": info,
                     "depth_profile": {"width": 848, "height": 480, "format": "Z16", "fps": 30},
                     "ir1_profile": {"width": 848, "height": 480, "format": "Y8", "fps": 30}},
        "provenance": {"current_sdk_sha256": SHA, "recorded_rosout_sha256": SHA,
                       "recorded_camera_info_sha256": SHA}}


def node_at(evidence, path):
    for key in path:
        evidence = evidence[key]
    return evidence

def set_at(path, index, value):
    return lambda evidence: operator.setitem(node_at(evidence, path), index, value)

def update_at(path, **values):
    return lambda evidence: node_at(evidence, path).update(values)

def drop_at(path):
    def mutate(evidence):
        del node_at(evidence, path[:-1])[path[-1]]
    return mutate


class GridEvidenceTests(unittest.TestCase):
    def assert_rejected(self, mutate, needle):
        evidence = bundle()
        mutate(evidence)
        result = validate_grid_evidence(evidence)
        self.assertIs(result["valid"], False)
        self.assertTrue(any(needle in reason for reason in result["reasons"]),
                        "%r not in %r" % (needle, result["reasons"]))

    def assert_accepted(self, evidence):
        result = validate_grid_evidence(evidence)
        self.assertIs(result["valid"], True, result["reasons"])
        self.assertEqual(result["reasons"], [])

    def test_valid_realistic_bundle(self):
        self.assert_accepted(bundle())

    def test_differences_within_tolerance_are_accepted(self):
        evidence = bundle()
        evidence["recorded"]["depth_camera_info"]["intrinsics"][0] += 5e-7
        evidence["current"]["depth_to_ir1"]["translation"][1] = 5e-10
        self.assert_accepted(evidence)

    def test_serial_mismatch_empty_or_missing(self):
        self.assert_rejected(update_at(("recorded",), serial="F9999999"), "serial")
        self.assert_rejected(update_at(("current",), serial=""), "serial")
        self.assert_rejected(update_at(("recorded",), serial="  "), "serial")

    def test_focal_and_principal_point_mismatch(self):
        self.assert_rejected(set_at(("current", "ir1", "intrinsics"), 2, CX + 2e-6), "intrinsics")
        self.assert_rejected(set_at(("recorded", "depth_camera_info", "intrinsics"), 0, FX + 1e-4),
                             "intrinsics")
        self.assert_rejected(set_at(("recorded", "depth_camera_info", "intrinsics"), 3, CY - 1.0),
                             "intrinsics")
        self.assert_rejected(set_at(("current", "depth", "intrinsics"), 1, 0.0), "focal")

    def test_ir2_baseline_translation_and_rotation(self):
        self.assert_rejected(update_at(("current", "depth_to_ir1"), translation=[0.05, 0, 0]),
                             "translation")
        self.assert_rejected(set_at(("current", "depth_to_ir1", "rotation"), 0, 1.0 + 1e-6),
                             "rotation")
        self.assert_rejected(set_at(("recorded", "depth_camera_info", "rectification"), 4, 0.999),
                             "rectification")

    def test_nonzero_distortion_and_wrong_length(self):
        self.assert_rejected(set_at(("recorded", "depth_camera_info", "coeffs"), 0, 0.01), "coeffs")
        self.assert_rejected(update_at(("current", "depth"), coeffs=[0.0, 0.0, 0.0]), "coeffs")

    def test_unsupported_models_and_formats(self):
        self.assert_rejected(update_at(("current", "depth"), distortion_model="plumb_bob"),
                             "distortion_model")
        self.assert_rejected(update_at(("recorded", "depth_camera_info"),
                                       distortion_model="Brown Conrady"), "distortion_model")
        self.assert_rejected(update_at(("current", "ir1"), format="Y16"), "format")
        self.assert_rejected(update_at(("recorded", "depth_profile"), format="z16"), "format")

    def test_dimension_mismatch_and_invalid_dimensions(self):
        self.assert_rejected(update_at(("recorded", "depth_profile"), width=640), "dimensions")
        self.assert_rejected(update_at(("current", "depth"), height=0), "positive integer")
        self.assert_rejected(update_at(("current", "ir1"), width=848.0), "positive integer")

    def test_profile_fps_mismatch_is_timestamp_independent(self):
        self.assert_rejected(update_at(("recorded", "ir1_profile"), fps=15), "fps")
        self.assert_rejected(update_at(("recorded", "depth_profile"), fps=0), "fps")

    def test_nonfinite_values(self):
        self.assert_rejected(set_at(("current", "depth", "intrinsics"), 0, float("nan")), "finite")
        self.assert_rejected(set_at(("recorded", "depth_camera_info", "intrinsics"), 1,
                                    float("inf")), "finite")

    def test_missing_fields_and_hashes(self):
        self.assert_rejected(drop_at(("current", "ir1")), "current.ir1")
        self.assert_rejected(drop_at(("recorded", "depth_camera_info", "frame_id")), "frame_id")
        self.assert_rejected(drop_at(("current",)), "current")
        self.assert_rejected(drop_at(("provenance", "recorded_rosout_sha256")), "hex digits")
        self.assert_rejected(update_at(("provenance",), current_sdk_sha256="abc"), "hex digits")
        self.assert_rejected(update_at(("provenance",), recorded_camera_info_sha256="g" * 64),
                             "hex digits")

    def test_invalid_types_and_wrong_depth_frame_id(self):
        self.assert_rejected(update_at(("recorded", "depth_profile"), fps=True), "fps")
        self.assert_rejected(update_at(("current", "depth"), intrinsics="425.877"), "finite")
        self.assert_rejected(update_at(("current",), serial=12345), "serial")
        self.assert_rejected(update_at(("recorded", "depth_camera_info"),
                                       frame_id="camera_color_optical_frame"), "frame_id")

    def test_malformed_bundle_and_reason_types(self):
        for bad in (None, [], "evidence", {}, {"current": {}}, {"provenance": None}):
            result = validate_grid_evidence(bad)
            self.assertIs(result["valid"], False)
            self.assertTrue(result["reasons"])
            self.assertTrue(all(isinstance(reason, str) for reason in result["reasons"]))


class ParentBoundaryTest(unittest.TestCase):
    def test_huge_integer_is_rejected_without_exception(self):
        e=bundle()
        e["current"]["ir1"]["intrinsics"][0]=10**1000
        self.assertFalse(validate_grid_evidence(e)["valid"])

class ProjectionContractTest(unittest.TestCase):
    def test_rectified_projection_must_match_intrinsics(self):
        e=bundle();e["recorded"]["depth_camera_info"]["projection"][2]+=1.
        self.assertFalse(validate_grid_evidence(e)["valid"])
    def test_projection_is_required(self):
        e=bundle();del e["recorded"]["depth_camera_info"]["projection"]
        self.assertFalse(validate_grid_evidence(e)["valid"])

if __name__ == "__main__":
    unittest.main()
