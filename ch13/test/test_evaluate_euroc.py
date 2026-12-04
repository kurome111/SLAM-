#!/usr/bin/env python3
"""Unit tests for the dependency-light EuRoC evaluator."""

import importlib.util
import math
import unittest
import tempfile
from pathlib import Path

import numpy as np


MODULE_PATH = Path(__file__).resolve().parents[1] / "tools/evaluate_euroc.py"
SPEC = importlib.util.spec_from_file_location("evaluate_euroc", MODULE_PATH)
EVALUATOR = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(EVALUATOR)


class EvaluateEurocTest(unittest.TestCase):
    def test_quaternion_rotation_round_trip(self):
        angle = 0.7
        rotation = np.array([
            [math.cos(angle), -math.sin(angle), 0.0],
            [math.sin(angle), math.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ])
        quaternion = EVALUATOR.rotation_to_quaternion(rotation)
        recovered = EVALUATOR.quaternion_to_rotation(*quaternion)
        np.testing.assert_allclose(recovered, rotation, atol=1e-10)

    def test_rigid_alignment_recovers_transform(self):
        source = np.array([
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 2.0, 0.0],
            [0.0, 0.0, 3.0],
        ])
        angle = -0.4
        expected_rotation = np.array([
            [math.cos(angle), -math.sin(angle), 0.0],
            [math.sin(angle), math.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ])
        expected_translation = np.array([1.5, -0.8, 0.25])
        target = (expected_rotation @ source.T).T + expected_translation

        rotation, translation = EVALUATOR.rigid_alignment(source, target)
        np.testing.assert_allclose(rotation, expected_rotation, atol=1e-10)
        np.testing.assert_allclose(
            translation, expected_translation, atol=1e-10)

    def test_read_run_statistics(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "statistics.txt"
            path.write_text(
                "frames=100\ntrajectory_coverage=0.75\nmode=test\n",
                encoding="utf-8")
            values = EVALUATOR.read_run_statistics(path)
        self.assertEqual(values["frames"], 100.0)
        self.assertEqual(values["trajectory_coverage"], 0.75)
        self.assertEqual(values["mode"], "test")


if __name__ == "__main__":
    unittest.main()
