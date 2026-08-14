import signal
import subprocess
import time
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

from racing_bringup.bag_recording import BagStopPolicy


class MissionBagRecorder(Node):
    def __init__(self) -> None:
        super().__init__("mission_bag_recorder")
        output_path_value = self.declare_parameter("output_path", "").value
        topics = list(
            self.declare_parameter("topics", Parameter.Type.STRING_ARRAY).value
        )
        stop_delay_s = self.declare_parameter("stop_delay_s", 5.0).value
        if not output_path_value or not topics:
            raise RuntimeError(
                "output_path and at least one topic are required"
            )

        output_path = Path(output_path_value)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        self._policy = BagStopPolicy(float(stop_delay_s))
        self._terminal_state: Optional[str] = None
        self._finished = False
        self._stopping = False
        self._process = subprocess.Popen(
            ["ros2", "bag", "record", "--output", str(output_path), *topics],
            start_new_session=True,
        )
        self.create_subscription(
            String, "/offboard_mission/state", self._on_state, 10
        )
        self.create_timer(0.1, self._tick)
        self.get_logger().info(f"Recording mission bag to {output_path}")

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
            self.get_logger().info(
                f"Stopping rosbag after terminal state {self._terminal_state}"
            )
            self.close()

    def close(self) -> None:
        if self._finished:
            return
        self._stopping = True
        if self._process.poll() is None:
            self._process.send_signal(signal.SIGINT)
            try:
                self._process.wait(timeout=30.0)
            except subprocess.TimeoutExpired:
                self.get_logger().error(
                    "rosbag did not stop in 30 s; terminating it"
                )
                self._process.terminate()
                self._process.wait(timeout=5.0)
        self._finished = True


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
