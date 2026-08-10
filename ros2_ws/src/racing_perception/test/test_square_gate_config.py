from pathlib import Path

import pytest
import yaml


def test_live_config_preserves_flight_bag_gate_calibration() -> None:
    config_path = Path(__file__).parents[1] / "config" / "square_gate.yaml"
    parameters = yaml.safe_load(config_path.read_text(encoding="utf-8"))[
        "square_gate_detector"
    ]["ros__parameters"]

    assert parameters["cluster_tolerance_m"] == pytest.approx(0.08)
    assert parameters["min_frame_score"] == pytest.approx(0.18)
