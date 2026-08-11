import unittest
from pathlib import Path

from racing_bringup.bag_recording import BagStopPolicy


class BagStopPolicyTest(unittest.TestCase):
    def test_complete_stops_after_postflight_delay(self) -> None:
        policy = BagStopPolicy(stop_delay_s=5.0)

        policy.observe_state("gate_cross", now_s=10.0)
        self.assertFalse(policy.should_stop(now_s=20.0))

        policy.observe_state("complete", now_s=20.0)
        self.assertFalse(policy.should_stop(now_s=24.99))
        self.assertTrue(policy.should_stop(now_s=25.0))

    def test_aborted_reason_is_also_a_terminal_state(self) -> None:
        policy = BagStopPolicy(stop_delay_s=2.0)

        policy.observe_state("aborted: flight health check failed", now_s=3.0)

        self.assertTrue(policy.should_stop(now_s=5.0))

    def test_repeated_terminal_messages_do_not_extend_deadline(self) -> None:
        policy = BagStopPolicy(stop_delay_s=5.0)

        policy.observe_state("complete", now_s=10.0)
        policy.observe_state("complete", now_s=12.0)

        self.assertTrue(policy.should_stop(now_s=15.0))

    def test_recorder_declares_topics_as_a_string_array(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "racing_bringup"
            / "mission_bag_recorder.py"
        ).read_text(encoding="utf-8")

        self.assertIn("Parameter.Type.STRING_ARRAY", source)


if __name__ == "__main__":
    unittest.main()
