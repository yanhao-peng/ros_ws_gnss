#!/usr/bin/env python3
import importlib.util
import math
from pathlib import Path
import unittest

import numpy as np


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "offline_imu_position_ekf.py"
SPEC = importlib.util.spec_from_file_location("offline_imu_position_ekf", str(SCRIPT))
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class OfflineEkfTest(unittest.TestCase):
    def test_quaternion_rotation(self):
        half = math.sqrt(0.5)
        rotation = MODULE.quaternion_matrix((half, 0.0, 0.0, half))
        rotated = rotation @ np.array([1.0, 0.0, 0.0])
        np.testing.assert_allclose(rotated, [0.0, 1.0, 0.0], atol=1.0e-12)

    def test_outlier_filter_holds_last_valid_position(self):
        times = np.array([0.0, 0.1, 0.2])
        positions = np.array([[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [0.2, 0.0, 0.0]])
        output, accepted, rejected = MODULE.reject_position_outliers(
            times, positions, max_speed=5.0
        )
        self.assertEqual(rejected, 1)
        self.assertEqual(accepted.tolist(), [True, False, True])
        np.testing.assert_allclose(output[:, 0], [0.0, 0.0, 0.2])

    def test_imu_prediction_improves_accelerating_dropout(self):
        imu_times = np.arange(0.0, 8.0, 0.01)
        acceleration = np.zeros((len(imu_times), 3))
        acceleration[(imu_times >= 2.0) & (imu_times < 3.0), 0] = 1.0
        acceleration[(imu_times >= 5.0) & (imu_times < 6.0), 0] = -1.0

        velocity = np.zeros(len(imu_times))
        position = np.zeros(len(imu_times))
        for index in range(1, len(imu_times)):
            dt = imu_times[index] - imu_times[index - 1]
            position[index] = (
                position[index - 1]
                + velocity[index - 1] * dt
                + 0.5 * acceleration[index - 1, 0] * dt * dt
            )
            velocity[index] = velocity[index - 1] + acceleration[index - 1, 0] * dt

        position_times = np.arange(0.0, 8.0, 0.1)
        truth = np.column_stack(
            [np.interp(position_times, imu_times, position), np.zeros((len(position_times), 2))]
        )
        skipped = set(
            np.flatnonzero((position_times >= 2.2) & (position_times <= 3.2))
        )
        held, _ = MODULE.legacy_dropout_outputs(truth, skipped, window_size=5)
        estimate = MODULE.run_ekf(
            imu_times,
            acceleration,
            position_times,
            truth,
            position_sigma=(0.01, 0.01, 0.01),
            acceleration_noise=0.1,
            bias_random_walk=0.001,
            skipped_measurements=skipped,
        )["position"]
        held_error = MODULE.horizontal_rmse(held, truth, skipped)
        ekf_error = MODULE.horizontal_rmse(estimate, truth, skipped)
        self.assertLess(ekf_error, held_error * 0.5)


if __name__ == "__main__":
    unittest.main()
