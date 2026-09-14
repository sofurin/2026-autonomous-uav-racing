import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from grid_evidence_io import load_verified_grid_evidence
from test_grid_evidence import bundle

class GridEvidenceIoTest(unittest.TestCase):
    def test_raw_reconstruction_matches_bundle(self):
        data=bundle()
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/"grid_evidence.json";path.write_text(json.dumps(data))
            with patch("grid_evidence_io.build_grid_evidence",return_value=copy.deepcopy(data)):
                self.assertEqual(load_verified_grid_evidence(path),data)
    def test_coherent_but_modified_bundle_cannot_replace_raw_evidence(self):
        data=bundle();changed=copy.deepcopy(data)
        changed["current"]["serial"]=changed["recorded"]["serial"]="another-device"
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/"grid_evidence.json";path.write_text(json.dumps(changed))
            with patch("grid_evidence_io.build_grid_evidence",return_value=data):
                with self.assertRaises(ValueError):load_verified_grid_evidence(path)
    def test_changed_raw_hash_fails(self):
        data=bundle();changed=copy.deepcopy(data);changed["provenance"]["current_sdk_sha256"]="f"*64
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/"grid_evidence.json";path.write_text(json.dumps(data))
            with patch("grid_evidence_io.build_grid_evidence",return_value=changed):
                with self.assertRaises(ValueError):load_verified_grid_evidence(path)
