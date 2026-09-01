import subprocess
import time
import math
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

from racing_bringup.bag_recording import (
    BagStopPolicy,
    collect_git_provenance,
    recording_process_initialization_guard,
    stop_process_group,
    validate_bag_artifact,
    write_bag_session_manifest,
)


class MissionBagRecorder(Node):
    def __init__(self) -> None:
        super().__init__("mission_bag_recorder")
        output_path_value = self.declare_parameter("output_path", "").value
        topics = list(
            self.declare_parameter("topics", Parameter.Type.STRING_ARRAY).value
        )
        stop_delay_s = self.declare_parameter("stop_delay_s", 5.0).value
        stop_on_mission_state = bool(
            self.declare_parameter("stop_on_mission_state", True).value
        )
        maximum_duration_s = float(
            self.declare_parameter("maximum_duration_s", 0.0).value
        )
        if not output_path_value or not topics:
            raise RuntimeError(
                "output_path and at least one topic are required"
            )
        if not math.isfinite(maximum_duration_s) or maximum_duration_s < 0.0:
            raise RuntimeError("maximum_duration_s must be finite and nonnegative")
        if not stop_on_mission_state and maximum_duration_s <= 0.0:
            raise RuntimeError(
                "a recorder without mission-state stopping requires a "
                "positive maximum_duration_s"
            )

        self._output_path = Path(output_path_value)
        self._output_path.parent.mkdir(parents=True, exist_ok=True)
        self._recorded_topics = topics
        self._policy = BagStopPolicy(
            float(stop_delay_s),
            maximum_duration_s=(
                maximum_duration_s if maximum_duration_s > 0.0 else None
            ),
        )
        self._terminal_state: Optional[str] = None
        self._finished = False
        self._finalized = False
        self._stopping = False
        self._process = subprocess.Popen(
            [
                "ros2",
                "bag",
                "record",
                "--output",
                str(self._output_path),
                *topics,
            ],
            start_new_session=True,
        )
        with recording_process_initialization_guard(self._process):
            self._policy.start(time.monotonic())
            if stop_on_mission_state:
                self.create_subscription(
                    String, "/offboard_mission/state", self._on_state, 10
                )
            self.create_timer(0.1, self._tick)
            # Start rosbag and create the terminal-state subscription before
            # the bounded Git probe.  A slow filesystem must not create a
            # multi-second hole at the beginning of retained flight evidence.
            self._source_git = collect_git_provenance(Path(__file__))
            self.get_logger().info(
                f"Recording mission bag to {self._output_path}"
            )

    @property
    def finished(self) -> bool:
        return self._finished

    def _on_state(self, message: String) -> None:
        had_deadline = self._policy.deadline_s is not None
        self._policy.observe_state(message.data, time.monotonic())
        if not had_deadline and self._policy.deadline_s is not None:
            self._terminal_state = message.data
            self.get_logger().info(
                f"Mission reached {message.data}; stopping bag in "
                f"{self._policy.stop_delay_s:.1f} s"
            )

    def _tick(self) -> None:
        exit_code = self._process.poll()
        if exit_code is not None:
            if not self._stopping:
                self.get_logger().error(
                    "rosbag recorder exited unexpectedly with code "
                    f"{exit_code}"
                )
            self._finished = True
        elif self._policy.should_stop(time.monotonic()):
            if self._policy.stop_reason == "maximum_duration":
                self._terminal_state = "bounded_duration"
                self.get_logger().info("Stopping rosbag at its bounded duration")
            else:
                self.get_logger().info(
                    "Stopping rosbag after terminal state "
                    f"{self._terminal_state}"
                )
            self.close()

    def close(self) -> None:
        if self._finalized:
            return
        self._stopping = True
        try:
            stop_result = stop_process_group(self._process)
            if stop_result.forced_termination:
                self.get_logger().error(
                    "rosbag required forced termination; attempting recovery"
                )
            validation = validate_bag_artifact(self._output_path)
            manifest_path = write_bag_session_manifest(
                output_path=self._output_path,
                terminal_state=self._terminal_state,
                recorder_exit_code=stop_result.exit_code,
                forced_termination=stop_result.forced_termination,
                validation=validation,
                source_git=self._source_git,
                recorded_topics=self._recorded_topics,
            )
            if validation.valid:
                self.get_logger().info(
                    f"Validated mission bag; session manifest: {manifest_path}"
                )
            else:
                self.get_logger().error(
                    "Mission bag validation failed; recovery evidence saved "
                    f"to {manifest_path}: {validation.detail}"
                )
        except Exception as error:
            self.get_logger().error(f"Failed to finalize mission bag: {error}")
        finally:
            self._finished = True
            self._finalized = True


def main(args=None) -> None:
    rclpy.init(args=args)
    node: Optional[MissionBagRecorder] = None
    try:
        node = MissionBagRecorder()
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
