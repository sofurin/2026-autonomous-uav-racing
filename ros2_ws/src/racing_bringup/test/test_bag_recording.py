import json
import signal
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from racing_bringup.bag_recording import (
    BagStopPolicy,
    stop_process_group,
    validate_bag_artifact,
    write_bag_session_manifest,
)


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

    def test_recorder_finalizes_and_audits_the_bag_on_every_exit(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "racing_bringup"
            / "mission_bag_recorder.py"
        ).read_text(encoding="utf-8")

        self.assertIn(
            "stop_result = stop_process_group(self._process)", source
        )
        self.assertIn(
            "validation = validate_bag_artifact(self._output_path)", source
        )
        self.assertIn("write_bag_session_manifest(", source)

    def test_process_group_is_interrupted_for_a_clean_rosbag_close(self) -> None:
        class FakeProcess:
            pid = 42
            returncode = 0

            def poll(self):
                return None

            def wait(self, timeout):
                self.returncode = 0
                return 0

        signals = []
        result = stop_process_group(
            FakeProcess(),
            kill_group=lambda pid, sent_signal: signals.append(
                (pid, sent_signal)
            ),
        )

        self.assertEqual(signals, [(42, signal.SIGINT)])
        self.assertEqual(result.exit_code, 0)
        self.assertFalse(result.forced_termination)

    def test_missing_metadata_is_reindexed_before_validation(self) -> None:
        with tempfile.TemporaryDirectory() as temporary_directory:
            output_path = Path(temporary_directory) / "flight"
            output_path.mkdir()
            (output_path / "flight_0.db3").write_bytes(b"sqlite")
            commands = []

            def run(command, **kwargs):
                commands.append(command)
                if command[2] == "reindex":
                    (output_path / "metadata.yaml").write_text(
                        "rosbag2_bagfile_information: {}\n",
                        encoding="utf-8",
                    )
                return SimpleNamespace(returncode=0, stdout="ok", stderr="")

            result = validate_bag_artifact(output_path, run_command=run)

            self.assertEqual(commands[0][0:3], ["ros2", "bag", "reindex"])
            self.assertEqual(commands[1][0:3], ["ros2", "bag", "info"])
            self.assertTrue(result.reindexed)
            self.assertTrue(result.valid)

    def test_session_manifest_survives_next_to_the_bag_directory(self) -> None:
        with tempfile.TemporaryDirectory() as temporary_directory:
            output_path = Path(temporary_directory) / "flight"
            output_path.mkdir()
            (output_path / "metadata.yaml").write_text(
                "rosbag2_bagfile_information: {}\n", encoding="utf-8"
            )
            (output_path / "flight_0.db3").write_bytes(b"sqlite")

            manifest_path = write_bag_session_manifest(
                output_path=output_path,
                terminal_state="complete",
                recorder_exit_code=0,
                forced_termination=False,
                validation=SimpleNamespace(
                    valid=True, reindexed=False, detail="ok"
                ),
            )
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

            self.assertEqual(
                manifest_path, output_path.parent / "flight.session.json"
            )
            self.assertEqual(manifest["terminal_state"], "complete")
            self.assertTrue(manifest["bag_valid"])
            self.assertEqual(
                manifest["storage_files"],
                [{"name": "flight_0.db3", "size_bytes": 6}],
            )
            self.assertEqual(len(manifest["metadata_sha256"]), 64)


if __name__ == "__main__":
    unittest.main()
