from pathlib import Path
import sys

import pytest
import yaml


sys.path.insert(0, str(Path("scripts/calibration").resolve()))

from prepare_openvins import prepare_openvins  # noqa: E402


LEFT = "/camera/realsense2_camera/infra1/image_rect_raw"
RIGHT = "/camera/realsense2_camera/infra2/image_rect_raw"


def _write_yaml(path: Path, value: dict) -> None:
    path.write_text(yaml.safe_dump(value, sort_keys=False), encoding="utf-8")


def _inputs(tmp_path: Path) -> tuple[Path, Path]:
    imu = tmp_path / "imu.yaml"
    _write_yaml(
        imu,
        {
            "accelerometer_noise_density": 0.01,
            "accelerometer_random_walk": 0.001,
            "gyroscope_noise_density": 0.0002,
            "gyroscope_random_walk": 0.00002,
            "rostopic": "/px4/imu",
            "update_rate": 100.0,
        },
    )
    imucam = tmp_path / "camchain-imucam.yaml"
    identity = [
        [1.0, 0.0, 0.0, 0.1],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    baseline = [
        [1.0, 0.0, 0.0, -0.05],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    camera = {
        "camera_model": "pinhole",
        "distortion_model": "radtan",
        "distortion_coeffs": [0.0, 0.0, 0.0, 0.0],
        "intrinsics": [430.0, 430.0, 424.0, 240.0],
        "resolution": [848, 480],
        "T_cam_imu": identity,
        "timeshift_cam_imu": 0.002,
    }
    _write_yaml(
        imucam,
        {
            "cam0": {**camera, "rostopic": LEFT, "cam_overlaps": [1]},
            "cam1": {
                **camera,
                "rostopic": RIGHT,
                "cam_overlaps": [0],
                "T_cn_cnm1": baseline,
            },
        },
    )
    return imu, imucam


def test_prepare_openvins_inverts_kalibr_transform_and_stages_files(
    tmp_path: Path,
) -> None:
    imu, imucam = _inputs(tmp_path)
    output = tmp_path / "approved"

    report = prepare_openvins(imu, imucam, output)

    assert report["stereo_baseline_m"] == pytest.approx(0.05)
    estimator = (output / "estimator_config.yaml").read_text(encoding="utf-8")
    assert 'relative_config_imu: "kalibr_imu_chain.yaml"' in estimator
    assert "try_zupt: true" in estimator
    assert "zupt_only_at_beginning: true" in estimator
    assert "calib_cam_extrinsics: false" in estimator
    assert "calib_cam_intrinsics: false" in estimator
    assert "calib_cam_timeoffset: false" in estimator
    imucam_text = (output / "kalibr_imucam_chain.yaml").read_text(
        encoding="utf-8"
    )
    assert imucam_text.startswith("%YAML:1.0\n---\n")
    assert "&id" not in imucam_text
    assert "*id" not in imucam_text
    chain = yaml.safe_load(imucam_text.split("\n", 2)[2])
    assert chain["cam0"]["T_imu_cam"][0][3] == pytest.approx(-0.1)
    assert "T_cam_imu" not in chain["cam0"]
    assert chain["cam0"]["rostopic"] == LEFT
    imu_text = (output / "kalibr_imu_chain.yaml").read_text(encoding="utf-8")
    assert imu_text.startswith("%YAML:1.0\n---\n")
    assert "&id" not in imu_text
    assert "*id" not in imu_text
    assert "  T_i_b:\n    - - 1.0" in imu_text
    imu_chain = yaml.safe_load(imu_text.split("\n", 2)[2])
    assert imu_chain["imu0"]["rostopic"] == "/px4/imu"


def test_prepare_openvins_rejects_wrong_hardware_topic(tmp_path: Path) -> None:
    imu, imucam = _inputs(tmp_path)
    data = yaml.safe_load(imucam.read_text(encoding="utf-8"))
    data["cam1"]["rostopic"] = "/wrong"
    _write_yaml(imucam, data)

    with pytest.raises(ValueError, match="cam1 rostopic"):
        prepare_openvins(imu, imucam, tmp_path / "approved")


def test_prepare_openvins_rejects_nonpositive_imu_noise(tmp_path: Path) -> None:
    imu, imucam = _inputs(tmp_path)
    data = yaml.safe_load(imu.read_text(encoding="utf-8"))
    data["gyroscope_random_walk"] = 0
    _write_yaml(imu, data)

    with pytest.raises(ValueError, match="gyroscope_random_walk"):
        prepare_openvins(imu, imucam, tmp_path / "approved")
