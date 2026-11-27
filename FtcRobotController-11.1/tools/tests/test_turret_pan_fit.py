#!/usr/bin/env python3
"""Checks for the offline turret mapping diagnostic; never touches robot hardware."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_camera_pan_fit import recordings

SOURCE = Path(__file__).resolve().parents[1] / "fit_turret_pan.py"
spec = importlib.util.spec_from_file_location("turret_pan_fit", SOURCE)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class TurretPanFitTest(unittest.TestCase):
    def test_recovers_mapping_without_camera_pitch_calibration(self):
        yaws = (-15, -10, 0, 5, 10, 15)
        expected_travel = 292.0
        gain = expected_travel * 20 / 13
        for pitch, roll in ((30, -8), (46, 3)):
            groups = recordings(yaws=yaws, pitch=pitch, roll=roll)
            positions = {name: 0.5 + yaw / gain for name, yaw in zip(groups, yaws)}
            report = module.fit(groups, positions, bootstraps=100)
            self.assertTrue(report["diagnostic_only"])
            for result in report["methods"].values():
                self.assertAlmostEqual(result["servo_travel_deg_assuming_gear_ratio"], expected_travel, delta=3)
                self.assertGreater(result["r_squared"], 0.999)
            self.assertAlmostEqual(report["pitch_independent_pairwise_check"]
                                   ["servo_travel_deg_assuming_gear_ratio"], expected_travel, delta=3)

    def test_matches_command_and_rejects_moving_recording(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "frames.jsonl"
            path.write_text("".join(json.dumps({"pID": 3, "v": 1, "ts": stamp}) + "\n"
                                    for stamp in (10, 20)))
            commands_path = Path(directory) / "commands.csv"
            commands_path.write_text("event,camera_timestamp,servo\nstep,8,0.5\nstep,30,0.6\n")
            commands = module.command_rows(commands_path)
            result = module.match_command(path, commands)
            self.assertEqual(result["servo_position"], 0.5)
            self.assertEqual(result["last_step_camera_timestamp_ms"], 8)
            with self.assertRaisesRegex(ValueError, "changed during"):
                module.match_command(path, [(8, 0.5), (15, 0.6)])
            with self.assertRaisesRegex(ValueError, "no command preceding"):
                module.match_command(path, [(30, 0.6)])

    def test_rejects_insufficient_servo_positions(self):
        groups = recordings(yaws=(-15, 0, 15))
        with self.assertRaisesRegex(ValueError, "three distinct"):
            module.fit(groups, {name: 0.5 for name in groups}, bootstraps=100)


if __name__ == "__main__":
    unittest.main(verbosity=1)
