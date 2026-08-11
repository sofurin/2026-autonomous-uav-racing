from pathlib import Path
import re


EXPECTED_TOPICS = (
    "/px4/imu",
    "/camera/realsense2_camera/infra1/image_rect_raw",
    "/camera/realsense2_camera/infra2/image_rect_raw",
)


def _referenced_file(config_text: str, key: str) -> str:
    match = re.search(
        rf"^\s*{re.escape(key)}\s*:\s*[\"']?([^\"'\s#]+)",
        config_text,
        re.MULTILINE,
    )
    if match is None:
        raise ValueError(f"OpenVINS config is missing {key}")
    return match.group(1)


def validate_openvins_config(
    config_path: str,
    *,
    approved: bool,
) -> Path:
    if not approved:
        raise ValueError(
            "OpenVINS calibration must be explicitly approved before use"
        )
    if not config_path.strip():
        raise ValueError("OpenVINS config_path must not be empty")

    estimator = Path(config_path).expanduser().resolve()
    if not estimator.is_file():
        raise ValueError(f"OpenVINS config does not exist: {estimator}")

    estimator_text = estimator.read_text(encoding="utf-8")
    referenced_paths = [
        estimator.parent
        / _referenced_file(estimator_text, "relative_config_imu"),
        estimator.parent
        / _referenced_file(estimator_text, "relative_config_imucam"),
    ]
    calibration_text = ""
    for referenced_path in referenced_paths:
        if not referenced_path.is_file():
            raise ValueError(
                f"OpenVINS calibration file does not exist: {referenced_path}"
            )
        calibration_text += referenced_path.read_text(encoding="utf-8")

    for topic in EXPECTED_TOPICS:
        if topic not in calibration_text:
            raise ValueError(
                f"OpenVINS calibration must use hardware topic {topic}"
            )
    return estimator
