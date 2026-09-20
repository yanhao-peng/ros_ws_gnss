#!/usr/bin/env python3
import importlib.util
from pathlib import Path
import unittest

import numpy as np


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "imu_position_ekf_node.py"
SPEC = importlib.util.spec_from_file_location("imu_position_ekf_node", str(SCRIPT))
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def calibrated_filter(**overrides):
    options = dict(
        calibration_seconds=0.1,
        minimum_calibration_samples=5,
        max_imu_gap=0.1,
        max_position_gap=3.0,
    )
    options.update(overrides)
    ekf = MODULE.ImuPositionEkf(**options)
    ekf.add_position(0.0, (0.0, 0.0, 0.0))
    for stamp in np.arange(0.0, 0.12, 0.01):
        ekf.add_imu(
            stamp,
            (0.0, 0.0, 0.0, 1.0),
            (0.1, -0.2, MODULE.GRAVITY + 0.3),
        )
    return ekf


class ImuPositionEkfTest(unittest.TestCase):
    def test_stationary_calibration_and_initialization(self):
        ekf = calibrated_filter()
        self.assertTrue(ekf.calibrated)
        self.assertTrue(ekf.initialized)
        np.testing.assert_allclose(
            ekf.body_acceleration_bias, [0.1, -0.2, 0.3], atol=1e-12
        )

    def test_acceleration_predicts_position_and_velocity(self):
        ekf = calibrated_filter()
        for stamp in np.arange(0.12, 1.12, 0.01):
            ekf.add_imu(
                stamp,
                (0.0, 0.0, 0.0, 1.0),
                (1.1, -0.2, MODULE.GRAVITY + 0.3),
            )
        self.assertAlmostEqual(ekf.state[0], 0.5, delta=0.02)
        self.assertAlmostEqual(ekf.state[3], 1.0, delta=0.02)

    def test_position_speed_outlier_is_rejected(self):
        ekf = calibrated_filter(max_speed=5.0)
        accepted, reason = ekf.add_position(0.2, (100.0, 0.0, 0.0))
        self.assertFalse(accepted)
        self.assertEqual(reason, "speed")
        self.assertEqual(ekf.rejected_position_count, 1)

    def test_imu_gap_resets_and_fresh_position_reinitializes(self):
        ekf = calibrated_filter()
        self.assertIsNotNone(
            ekf.add_imu(
                0.12,
                (0.0, 0.0, 0.0, 1.0),
                (0.1, -0.2, MODULE.GRAVITY + 0.3),
            )
        )
        self.assertIsNone(
            ekf.add_imu(
                0.50,
                (0.0, 0.0, 0.0, 1.0),
                (0.1, -0.2, MODULE.GRAVITY + 0.3),
            )
        )
        self.assertFalse(ekf.initialized)
        accepted, _ = ekf.add_position(0.51, (1.0, 2.0, 3.0))
        self.assertTrue(accepted)
        self.assertTrue(ekf.initialized)
        np.testing.assert_allclose(ekf.state[0:3], [1.0, 2.0, 3.0])

    def test_position_timeout_stops_unbounded_prediction(self):
        ekf = calibrated_filter(max_position_gap=0.2)
        for stamp in (0.12, 0.18, 0.24):
            ekf.add_imu(
                stamp,
                (0.0, 0.0, 0.0, 1.0),
                (0.1, -0.2, MODULE.GRAVITY + 0.3),
            )
        self.assertIsNone(
            ekf.add_imu(
                0.25,
                (0.0, 0.0, 0.0, 1.0),
                (0.1, -0.2, MODULE.GRAVITY + 0.3),
            )
        )
        self.assertFalse(ekf.initialized)


if __name__ == "__main__":
    unittest.main()
