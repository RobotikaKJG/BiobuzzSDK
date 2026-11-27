#!/usr/bin/env python3
"""Synthetic geometry checks for the offline camera-pan diagnostic."""
import importlib.util
import json
import hashlib
import subprocess
import sys
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np

SOURCE = Path(__file__).resolve().parents[1] / "fit_camera_pan.py"
spec = importlib.util.spec_from_file_location("camera_pan_fit", SOURCE)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def recordings(yaws=(-15, -10, 0, 5, 10, 15), pitch=43, roll=2.5, inconsistent=False):
    rng = np.random.default_rng(26)
    groups = {}
    pitch_rad, roll_rad = map(math.radians, (pitch, roll))
    for index, yaw in enumerate(yaws):
        yaw_rad = math.radians(yaw)
        frames = []
        height = 0.95 + ((-0.14 if index % 2 else 0.14) if inconsistent else 0)
        for frame in range(60):
            points = {}
            # One full-frame offset models correlated measurement noise.
            offset = rng.normal(0, [0.0005, 0.0005, 0.0015])
            for tag_id, lateral in zip(range(34, 38), (0.1651, 0.06985, -0.06985, -0.1651)):
                forward = 1.25 * math.cos(yaw_rad) + lateral * math.sin(yaw_rad)
                left = -1.25 * math.sin(yaw_rad) + lateral * math.cos(yaw_rad)
                right = -left
                down = forward * math.sin(pitch_rad) - height * math.cos(pitch_rad)
                z = forward * math.cos(pitch_rad) + height * math.sin(pitch_rad)
                x = right * math.cos(roll_rad) + down * math.sin(roll_rad)
                y = -right * math.sin(roll_rad) + down * math.cos(roll_rad)
                point = np.array([x, y, z]) + offset + rng.normal(0, [0.0007, 0.0007, 0.002])
                if frame == 13 and tag_id == 35:
                    point += [0.10, -0.12, 0.20]
                points[tag_id] = point
            frames.append(points)
        groups[f"pan{index}"] = frames
    return groups


class CameraPanFitTest(unittest.TestCase):
    def test_recovers_pitch_and_clockwise_roll(self):
        result = module.fit(recordings(), bootstraps=150)
        self.assertTrue(result["usable"], result["reasons"])
        self.assertAlmostEqual(result["pitch_deg_diagnostic"], 43, delta=0.6)
        self.assertAlmostEqual(result["roll_deg_diagnostic"], 2.5, delta=0.3)
        self.assertAlmostEqual(result["tag_row_height_above_lens_m"], 0.95, delta=0.015)
        self.assertLess(result["normal_crosscheck_disagreement_deg"], 1)
        self.assertGreater(result["maximum_row_direction_change_deg"], 25)
        self.assertEqual(result["frame_block_length"], 5)
        self.assertGreater(result["hierarchical_valid_resamples"], 100)

    def test_rejects_single_pan(self):
        result = module.fit(recordings(yaws=(0,)), bootstraps=100)
        self.assertFalse(result["usable"])
        self.assertTrue(any("three distinct" in reason for reason in result["reasons"]))

    def test_rejects_poor_coverage(self):
        result = module.fit(recordings(yaws=(-2, 0, 2)), bootstraps=100)
        self.assertFalse(result["usable"])
        self.assertTrue(any("coverage" in reason or "collinear" in reason for reason in result["reasons"]))

    def test_rejects_inconsistent_plane(self):
        result = module.fit(recordings(inconsistent=True), bootstraps=100)
        self.assertFalse(result["usable"])
        self.assertTrue(any("residual" in reason or "disagree" in reason
                            or "uncertainty" in reason or "omitted" in reason
                            for reason in result["reasons"]))

    def test_reader_rejects_repeated_or_invalid_frames(self):
        valid = {"pID": 3, "v": 1, "ts": 1, "Fiducial": [
            {"fID": tag, "t6t_cs": [0, 0, 1, 0, 0, 0]} for tag in range(34, 38)]}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "frames.jsonl"
            frames = [valid, valid, dict(valid, ts=2, pID=0), dict(valid, ts=3, v=0)]
            path.write_text("".join(json.dumps(frame) + "\n" for frame in frames))
            self.assertEqual(len(module.read_group(path)), 1)
            original = path.read_bytes()
            self.assertEqual(len(path.read_text().splitlines()), 4)
            command = [sys.executable, str(Path(__file__).resolve().parents[1] / "fit_camera_pan.py"),
                       f"centre={path}", "--bootstraps", "100"]
            result = subprocess.run(command, capture_output=True, text=True, check=True)
            report = json.loads(result.stdout)
            self.assertFalse(report["usable"])
            self.assertEqual(report["input_recordings"][0]["sha256"], hashlib.sha256(original).hexdigest())
            blocked = subprocess.run(command + ["--output", str(path)], capture_output=True, text=True)
            self.assertNotEqual(blocked.returncode, 0)
            self.assertEqual(path.read_bytes(), original)


if __name__ == "__main__":
    unittest.main(verbosity=1)
