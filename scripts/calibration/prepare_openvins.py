#!/usr/bin/env python3
"""Validate Kalibr/Allan outputs and stage an OpenVINS configuration."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import shutil
from typing import Any

import yaml


IMU_TOPIC = "/px4/imu"
CAMERA_TOPICS = (
    "/camera/realsense2_camera/infra1/image_rect_raw",
    "/camera/realsense2_camera/infra2/image_rect_raw",
)
NOISE_KEYS = (
    "accelerometer_noise_density",
    "accelerometer_random_walk",
    "gyroscope_noise_density",
    "gyroscope_random_walk",
)
IDENTITY_3 = [
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
]
ZERO_3 = [
    [0.0, 0.0, 0.0],
    [0.0, 0.0, 0.0],
    [0.0, 0.0, 0.0],
]
IDENTITY_4 = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
]


class _NoAliasSafeDumper(yaml.SafeDumper):
    def ignore_aliases(self, data: Any) -> bool:
        return True

    def increase_indent(
        self,
        flow: bool = False,
        indentless: bool = False,
    ) -> None:
        return super().increase_indent(flow, False)


def _dump_opencv_yaml(value: dict[str, Any]) -> str:
    body = yaml.dump(
        value,
        Dumper=_NoAliasSafeDumper,
        sort_keys=False,
    )
    return "%YAML:1.0\n---\n" + body


def _load_yaml(path: Path) -> dict[str, Any]:
    text = path.read_text(encoding="utf-8")
    if text.startswith("%YAML:1.0"):
        text = text.split("\n", 1)[1]
    value = yaml.safe_load(text)
    if not isinstance(value, dict):
        raise ValueError(f"YAML root must be a mapping: {path}")
    return value


def _positive_number(value: Any, name: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be a positive finite number") from error
    if not math.isfinite(number) or number <= 0:
        raise ValueError(f"{name} must be a positive finite number")
    return number


def _matrix4(value: Any, name: str) -> list[list[float]]:
    if (
        not isinstance(value, list)
        or len(value) != 4
        or any(not isinstance(row, list) or len(row) != 4 for row in value)
    ):
        raise ValueError(f"{name} must be a 4x4 matrix")
    matrix = [[float(cell) for cell in row] for row in value]
    if any(not math.isfinite(cell) for row in matrix for cell in row):
        raise ValueError(f"{name} contains a non-finite value")
    if any(abs(matrix[3][index] - IDENTITY_4[3][index]) > 1e-6 for index in range(4)):
        raise ValueError(f"{name} has an invalid homogeneous last row")
    return matrix


def _invert_rigid(matrix: list[list[float]], name: str) -> list[list[float]]:
    rotation = [row[:3] for row in matrix[:3]]
    for row in range(3):
        for column in range(3):
            dot = sum(
                rotation[index][row] * rotation[index][column]
                for index in range(3)
            )
            expected = 1.0 if row == column else 0.0
            if abs(dot - expected) > 0.03:
                raise ValueError(f"{name} rotation is not orthonormal")
    determinant = (
        rotation[0][0]
        * (rotation[1][1] * rotation[2][2] - rotation[1][2] * rotation[2][1])
        - rotation[0][1]
        * (rotation[1][0] * rotation[2][2] - rotation[1][2] * rotation[2][0])
        + rotation[0][2]
        * (rotation[1][0] * rotation[2][1] - rotation[1][1] * rotation[2][0])
    )
    if abs(determinant - 1.0) > 0.03:
        raise ValueError(f"{name} rotation determinant is not +1")

    inverse_rotation = [
        [rotation[column][row] for column in range(3)]
        for row in range(3)
    ]
    translation = [matrix[row][3] for row in range(3)]
    inverse_translation = [
        -sum(inverse_rotation[row][column] * translation[column] for column in range(3))
        for row in range(3)
    ]
    return [
        inverse_rotation[row] + [inverse_translation[row]]
        for row in range(3)
    ] + [[0.0, 0.0, 0.0, 1.0]]


def _norm_translation(matrix: list[list[float]]) -> float:
    return math.sqrt(sum(matrix[row][3] ** 2 for row in range(3)))


def _prepare_imu(source: dict[str, Any]) -> dict[str, Any]:
    noises = {
        key: _positive_number(source.get(key), key)
        for key in NOISE_KEYS
    }
    if source.get("rostopic") != IMU_TOPIC:
        raise ValueError(f"IMU rostopic must be {IMU_TOPIC}")
    update_rate = _positive_number(source.get("update_rate"), "update_rate")
    if not 80.0 <= update_rate <= 500.0:
        raise ValueError("update_rate must be between 80 and 500 Hz")
    return {
        "imu0": {
            "T_i_b": IDENTITY_4,
            **noises,
            "rostopic": IMU_TOPIC,
            "time_offset": 0.0,
            "update_rate": update_rate,
            "model": "kalibr",
            "Tw": IDENTITY_3,
            "R_IMUtoGYRO": IDENTITY_3,
            "Ta": IDENTITY_3,
            "R_IMUtoACC": IDENTITY_3,
            "Tg": ZERO_3,
        }
    }


def _prepare_imucam(source: dict[str, Any]) -> tuple[dict[str, Any], float]:
    output: dict[str, Any] = {}
    for index, topic in enumerate(CAMERA_TOPICS):
        name = f"cam{index}"
        camera = source.get(name)
        if not isinstance(camera, dict):
            raise ValueError(f"missing {name}")
        if camera.get("rostopic") != topic:
            raise ValueError(f"{name} rostopic must be {topic}")
        if camera.get("camera_model") != "pinhole":
            raise ValueError(f"{name} camera_model must be pinhole")
        if camera.get("distortion_model") != "radtan":
            raise ValueError(f"{name} distortion_model must be radtan")
        if camera.get("resolution") != [848, 480]:
            raise ValueError(f"{name} resolution must be [848, 480]")
        if len(camera.get("intrinsics", [])) != 4:
            raise ValueError(f"{name} intrinsics must contain four values")
        if len(camera.get("distortion_coeffs", [])) != 4:
            raise ValueError(f"{name} distortion_coeffs must contain four values")

        converted = dict(camera)
        if "T_cam_imu" in converted:
            kalibr_transform = _matrix4(
                converted.pop("T_cam_imu"), f"{name}.T_cam_imu"
            )
            converted["T_imu_cam"] = _invert_rigid(
                kalibr_transform, f"{name}.T_cam_imu"
            )
        elif "T_imu_cam" in converted:
            converted["T_imu_cam"] = _matrix4(
                converted["T_imu_cam"], f"{name}.T_imu_cam"
            )
        else:
            raise ValueError(f"{name} is missing T_cam_imu")

        if _norm_translation(converted["T_imu_cam"]) > 1.0:
            raise ValueError(f"{name} IMU-camera translation exceeds 1 metre")
        timeshift = float(converted.get("timeshift_cam_imu", 0.0))
        if not math.isfinite(timeshift) or abs(timeshift) > 0.1:
            raise ValueError(f"{name} timeshift_cam_imu exceeds 0.1 seconds")
        output[name] = converted

    stereo = _matrix4(
        output["cam1"].get("T_cn_cnm1"), "cam1.T_cn_cnm1"
    )
    baseline = _norm_translation(stereo)
    if not 0.035 <= baseline <= 0.08:
        raise ValueError(
            f"D435 stereo baseline {baseline:.4f} m is outside 0.035-0.080 m"
        )
    return output, baseline


def prepare_openvins(
    imu_path: Path,
    imucam_path: Path,
    output_dir: Path,
) -> dict[str, Any]:
    """Validate physical calibration outputs and stage unapproved config files."""
    imu_chain = _prepare_imu(_load_yaml(imu_path))
    imucam_chain, baseline = _prepare_imucam(_load_yaml(imucam_path))
    if output_dir.exists() and any(output_dir.iterdir()):
        raise ValueError(f"output directory is not empty: {output_dir}")
    output_dir.mkdir(parents=True, exist_ok=True)

    (output_dir / "kalibr_imu_chain.yaml").write_text(
        _dump_opencv_yaml(imu_chain),
        encoding="utf-8",
    )
    (output_dir / "kalibr_imucam_chain.yaml").write_text(
        _dump_opencv_yaml(imucam_chain),
        encoding="utf-8",
    )
    template = Path(__file__).with_name("openvins_estimator_template.yaml")
    shutil.copyfile(template, output_dir / "estimator_config.yaml")
    report = {
        "ready_for_manual_review": True,
        "approved": False,
        "imu_topic": IMU_TOPIC,
        "camera_topics": list(CAMERA_TOPICS),
        "stereo_baseline_m": round(baseline, 6),
        "output_dir": str(output_dir.resolve()),
    }
    (output_dir / "validation_report.json").write_text(
        json.dumps(report, indent=2) + "\n",
        encoding="utf-8",
    )
    return report


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--imu", type=Path, required=True)
    parser.add_argument("--imucam", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    try:
        report = prepare_openvins(args.imu, args.imucam, args.output_dir)
    except (OSError, ValueError, yaml.YAMLError) as error:
        print(f"ERROR: {error}")
        return 2
    print(json.dumps(report, indent=2))
    print("Manual PDF/report review is still required; this does not approve flight use.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
