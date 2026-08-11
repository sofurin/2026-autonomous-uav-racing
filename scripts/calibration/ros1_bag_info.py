#!/usr/bin/env python3
"""Print a compact topic/rate summary for a ROS1 bag."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from rosbags.rosbag1 import Reader


def inspect_bag(path: Path) -> dict:
    with Reader(path) as reader:
        counts: dict[str, int] = {}
        types: dict[str, str] = {}
        for connection in reader.connections:
            counts[connection.topic] = connection.msgcount
            types[connection.topic] = connection.msgtype
        duration = max(0.0, (reader.end_time - reader.start_time) / 1e9)
    return {
        "path": str(path.resolve()),
        "duration_seconds": round(duration, 6),
        "topics": {
            topic: {
                "type": types[topic],
                "message_count": count,
                "rate_hz": round(count / duration, 3) if duration else 0.0,
            }
            for topic, count in sorted(counts.items())
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", type=Path)
    args = parser.parse_args()
    print(json.dumps(inspect_bag(args.bag), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
