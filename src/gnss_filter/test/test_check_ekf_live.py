#!/usr/bin/env python3
import importlib.util
from pathlib import Path
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "check_ekf_live.py"
SPEC = importlib.util.spec_from_file_location("check_ekf_live", str(SCRIPT))
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class EvaluateLiveCheckTest(unittest.TestCase):
    def test_valid_snapshot_passes(self):
        snapshot = {
            "status": {"mode": "running", "rejected_positions": 0, "resets": 0},
            "output_count": 2000,
            "output_rate_hz": 199.8,
            "non_monotonic_stamps": 0,
            "invalid_outputs": 0,
        }
        self.assertEqual(MODULE.evaluate(snapshot, 150.0, 0, 0), [])

    def test_faults_are_reported(self):
        snapshot = {
            "status": {"mode": "waiting_for_position", "rejected_positions": 2, "resets": 1},
            "output_count": 5,
            "output_rate_hz": 2.0,
            "non_monotonic_stamps": 1,
            "invalid_outputs": 1,
        }
        failures = MODULE.evaluate(snapshot, 150.0, 0, 0)
        self.assertEqual(len(failures), 6)


if __name__ == "__main__":
    unittest.main()
