from pathlib import Path
import unittest


LAUNCH_DIR = Path(__file__).resolve().parents[1] / "launch"


class GateAlignmentLaunchContractTest(unittest.TestCase):
    def test_hardware_launch_forwards_gate_alignment_opt_in(self) -> None:
        source = (LAUNCH_DIR / "hardware.launch.py").read_text(encoding="utf-8")

        self.assertIn(
            'DeclareLaunchArgument("enable_gate_alignment", default_value="false")',
            source,
        )
        self.assertIn('"enable_gate_alignment": enable_gate_alignment', source)

    def test_gate_alignment_launch_is_manual_and_never_commands_forward_phase(
        self,
    ) -> None:
        source = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")

        self.assertIn('"enable_gate_alignment": "true"', source)
        self.assertIn('"auto_start": "false"', source)
        self.assertIn('"allow_arming_command": "false"', source)
        self.assertIn('"forward_distance_m": "0.0"', source)
        self.assertIn(
            "aligns to the detected gate, then lands without crossing", source
        )

    def test_hardware_uses_proven_visual_odometry_output_rate(self) -> None:
        source = (LAUNCH_DIR / "hardware.launch.py").read_text(encoding="utf-8")

        self.assertIn('"pose_topic_in": "/ov_msckf/poseimu"', source)
        self.assertIn('"pose_fallback_delay_s": 0.12', source)
        self.assertIn('"max_output_rate_hz": 35.0', source)
        self.assertIn('"forward_velocity": False', source)

    def test_gate_alignment_debounces_only_prediction_error_spikes(self) -> None:
        hardware = (LAUNCH_DIR / "hardware.launch.py").read_text(encoding="utf-8")
        gate = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")

        self.assertIn(
            '"prediction_error_consecutive_samples", default_value="1"',
            hardware,
        )
        self.assertIn(
            '"prediction_error_consecutive_samples": "3"',
            gate,
        )
