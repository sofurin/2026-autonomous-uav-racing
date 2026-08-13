#!/usr/bin/env python3
"""Inspect rosbag2 metadata for UAV camera/IMU calibration suitability."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import yaml


IMU_TOPIC = "/px4/imu"
LEFT_IMAGE_TOPIC = "/camera/realsense2_camera/infra1/image_rect_raw"
RIGHT_IMAGE_TOPIC = "/camera/realsense2_camera/infra2/image_rect_raw"

PROFILE_REQUIREMENTS = {
    "allan": {
        "minimum_duration_seconds": 10_800,
        "minimum_rates_hz": {IMU_TOPIC: 80.0},
    },
    "stereo": {
        "minimum_duration_seconds": 60,
        "minimum_rates_hz": {
            LEFT_IMAGE_TOPIC: 20.0,
            RIGHT_IMAGE_TOPIC: 20.0,
        },
    },
    "imu-camera": {
        "minimum_duration_seconds": 60,
        "minimum_rates_hz": {
            IMU_TOPIC: 80.0,
            LEFT_IMAGE_TOPIC: 20.0,
            RIGHT_IMAGE_TOPIC: 20.0,
        },
    },
}


def conversion_topics(profile: str) -> tuple[str, ...]:
    """Return only standard ROS messages required by a calibration profile."""
    if profile == "allan":
        return (IMU_TOPIC,)
    if profile == "stereo":
        return (LEFT_IMAGE_TOPIC, RIGHT_IMAGE_TOPIC)
    if profile == "imu-camera":
        return (IMU_TOPIC, LEFT_IMAGE_TOPIC, RIGHT_IMAGE_TOPIC)
    raise ValueError(f"unknown calibration profile: {profile}")


def evaluate_metadata(metadata: dict[str, Any], profile: str) -> dict[str, Any]:
    """Evaluate rosbag2 metadata without opening large storage files."""
    if profile not in PROFILE_REQUIREMENTS:
        raise ValueError(f"unknown calibration profile: {profile}")

    info = metadata.get("rosbag2_bagfile_information")
    if not isinstance(info, dict):
        return {
            "profile": profile,
            "valid": False,
            "suitable": False,
            "problems": ["missing_rosbag2_bagfile_information"],
            "topics": {},
        }

    duration_ns = info.get("duration", {}).get("nanoseconds", 0)
    duration_seconds = float(duration_ns) / 1_000_000_000
    topic_entries = info.get("topics_with_message_count", [])
    topics: dict[str, dict[str, Any]] = {}
    for entry in topic_entries:
        topic_metadata = entry.get("topic_metadata", {})
        name = topic_metadata.get("name")
        if not isinstance(name, str):
            continue
        count = int(entry.get("message_count", 0))
        rate = count / duration_seconds if duration_seconds > 0 else 0.0
        topics[name] = {
            "type": topic_metadata.get("type", ""),
            "message_count": count,
            "rate_hz": round(rate, 3),
        }

    problems: list[str] = []
    requirements = PROFILE_REQUIREMENTS[profile]
    for topic, minimum_rate in requirements["minimum_rates_hz"].items():
        if topic not in topics:
            problems.append(f"missing_topic:{topic}")
            continue
        if topics[topic]["rate_hz"] < minimum_rate:
            problems.append(f"rate_below_{minimum_rate:g}_hz:{topic}")

    minimum_duration = requirements["minimum_duration_seconds"]
    if duration_seconds < minimum_duration:
        problems.append(f"duration_below_{minimum_duration}_seconds")

    invalid_prefixes = ("missing_rosbag", "missing_topic", "rate_below")
    valid = not any(problem.startswith(invalid_prefixes) for problem in problems)
    return {
        "profile": profile,
        "valid": valid,
        "suitable": not problems,
        "duration_seconds": round(duration_seconds, 3),
        "message_count": int(info.get("message_count", 0)),
        "topics": topics,
        "problems": problems,
    }


def load_metadata(bag_path: Path) -> dict[str, Any]:
    """Load metadata.yaml from a rosbag2 directory or explicit file."""
    metadata_path = bag_path
    if bag_path.is_dir():
        metadata_path = bag_path / "metadata.yaml"
    if not metadata_path.is_file():
        raise FileNotFoundError(f"rosbag2 metadata does not exist: {metadata_path}")
    return yaml.safe_load(metadata_path.read_text(encoding="utf-8"))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", type=Path)
    parser.add_argument(
        "--profile",
        choices=tuple(PROFILE_REQUIREMENTS),
        required=True,
    )
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()

    report = evaluate_metadata(load_metadata(args.bag), args.profile)
    if args.json:
        print(json.dumps(report, indent=2, sort_keys=True))
    else:
        print(f"profile: {report['profile']}")
        print(f"valid: {str(report['valid']).lower()}")
        print(f"suitable: {str(report['suitable']).lower()}")
        print(f"duration_seconds: {report.get('duration_seconds', 0)}")
        for topic, details in report["topics"].items():
            print(
                f"{topic}: {details['message_count']} messages, "
                f"{details['rate_hz']} Hz"
            )
        for problem in report["problems"]:
            print(f"problem: {problem}")

    if not report["valid"]:
        return 2
    return 0 if report["suitable"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
