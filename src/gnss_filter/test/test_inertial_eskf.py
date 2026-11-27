#!/usr/bin/env python3
"""Nonlinear model, Jacobian, covariance and sensor-time regression tests."""

import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from gnss_filter.eskf import (GRAVITY, InertialEskf, normalize_quaternion,
                             predict_nominal, prediction_matrices,
                             quaternion_difference, quaternion_exp,
                             quaternion_product, rotation_matrix)
from gnss_filter.eskf_runtime import ImuPositionEskf


def boxplus(state, error):
    value = state.copy()
    value[:6] += error[:6]
    value[6:10] = normalize_quaternion(quaternion_product(state[6:10], quaternion_exp(error[6:9])))
    value[10:13] += error[9:12]
    value[13:16] += error[12:15]
    return value


def boxminus(reference, value):
    return np.r_[value[:6]-reference[:6], quaternion_difference(reference[6:10], value[6:10]),
                 value[10:16]-reference[10:16]]


def calibrated_filter(**overrides):
    options = dict(calibration_seconds=0.1, minimum_calibration_samples=5)
    options.update(overrides)
    estimator = ImuPositionEskf(**options)
    for index in range(12):
        stamp = index * 0.01
        if index % 5 == 0:
            estimator.add_position(stamp, [0., 0., 0.])
        estimator.add_imu(stamp, [0., 0., 0., 1.], [0.1, -0.2, GRAVITY+0.3], [0.005, -0.003, 0.001])
    return estimator


class InertialEskfTest(unittest.TestCase):
    def initialized_filter(self):
        estimator = InertialEskf()
        estimator.initialize([1., -2., 3.], quaternion_exp(np.array([.3, -.2, 1.])),
                             [.1, -.2, .05], [.005, -.003, .001])
        estimator.state[3:6] = [.5, -.4, .2]
        return estimator

    def test_state_jacobian_matches_central_finite_difference(self):
        estimator = self.initialized_filter()
        state = estimator.state
        acceleration, omega, dt = np.array([.6, -.3, 9.6]), np.array([.3, .2, -.5]), .03
        reference = predict_nominal(state, acceleration, omega, dt)
        analytic, _ = prediction_matrices(state, acceleration, omega, dt)
        numerical = np.zeros((15, 15))
        for axis in range(15):
            delta = np.eye(15)[axis] * 1.0e-6
            plus = predict_nominal(boxplus(state, delta), acceleration, omega, dt)
            minus = predict_nominal(boxplus(state, -delta), acceleration, omega, dt)
            numerical[:, axis] = (boxminus(reference, plus)-boxminus(reference, minus)) / 2.0e-6
        np.testing.assert_allclose(analytic, numerical, atol=3e-8, rtol=2e-5)

    def test_noise_jacobian_matches_finite_difference(self):
        estimator = self.initialized_filter()
        acceleration, omega, dt = np.array([.6, -.3, 9.6]), np.array([.3, .2, -.5]), .03
        reference = predict_nominal(estimator.state, acceleration, omega, dt)
        _, analytic = prediction_matrices(estimator.state, acceleration, omega, dt)
        numerical = np.zeros((15, 6))
        for axis in range(6):
            delta = np.eye(6)[axis] * 1.0e-6
            plus = predict_nominal(estimator.state, acceleration-delta[:3], omega-delta[3:], dt)
            minus = predict_nominal(estimator.state, acceleration+delta[:3], omega+delta[3:], dt)
            numerical[:, axis] = (boxminus(reference, plus)-boxminus(reference, minus)) / 2.0e-6
        np.testing.assert_allclose(analytic, numerical, atol=3e-8, rtol=2e-5)

    def test_rotating_body_acceleration_matches_analytic_trajectory(self):
        estimator = InertialEskf()
        estimator.initialize(np.zeros(3), [0., 0., 0., 1.], np.zeros(3), np.zeros(3))
        acceleration, yaw_rate, dt = .5, .25, .01
        for _ in range(200):
            estimator.predict([acceleration, 0., GRAVITY], [0., 0., yaw_rate], dt)
        time = 2.0
        truth = np.array([acceleration/yaw_rate**2 * (1-math.cos(yaw_rate*time)),
                          acceleration/yaw_rate**2 * (yaw_rate*time-math.sin(yaw_rate*time)), 0.])
        np.testing.assert_allclose(estimator.state[:3], truth, atol=2e-5)
        np.testing.assert_allclose(estimator.state[6:10], quaternion_exp(np.array([0., 0., yaw_rate*time])), atol=1e-12)

    def test_position_update_corrects_attitude_and_both_biases(self):
        estimator = InertialEskf()
        estimator.initialize(np.zeros(3), [0., 0., 0., 1.], np.zeros(3), np.zeros(3))
        estimator.predict([0., 0., GRAVITY], [0., 0., 0.], .05)
        self.assertTrue(estimator.correct_position([.01, -.01, 0.]))
        self.assertGreater(np.linalg.norm(estimator.state[6:9]), 1e-8)
        self.assertGreater(np.linalg.norm(estimator.state[10:13]), 1e-9)
        self.assertGreater(np.linalg.norm(estimator.state[13:16]), 1e-12)

    def test_innovation_gate_preserves_state_and_covariance(self):
        estimator = self.initialized_filter()
        before = estimator.snapshot()
        self.assertFalse(estimator.correct_position([100., 100., 100.]))
        np.testing.assert_array_equal(before[0], estimator.state)
        np.testing.assert_array_equal(before[1], estimator.covariance)
        self.assertGreater(estimator.last_nis, estimator.innovation_gate)

    def test_covariance_stays_symmetric_positive_and_quaternion_normalized(self):
        estimator = InertialEskf()
        estimator.initialize(np.zeros(3), [0., 0., 0., 1.], np.zeros(3), np.zeros(3))
        rng = np.random.RandomState(41)
        for index in range(600):
            estimator.predict(np.array([0., 0., GRAVITY])+rng.normal(0., .03, 3),
                              rng.normal(0., .002, 3), .005)
            if index % 20 == 0:
                estimator.correct_position(rng.normal(0., .01, 3))
        np.testing.assert_allclose(estimator.covariance, estimator.covariance.T, atol=1e-13)
        self.assertGreater(np.min(np.linalg.eigvalsh(estimator.covariance)), 0.)
        self.assertAlmostEqual(np.linalg.norm(estimator.state[6:10]), 1., places=13)

    def test_quaternion_sign_does_not_change_orientation(self):
        quaternion = quaternion_exp(np.array([.3, -.4, 2.]))
        np.testing.assert_allclose(rotation_matrix(quaternion), rotation_matrix(-quaternion), atol=1e-15)
        np.testing.assert_allclose(quaternion_difference(quaternion, -quaternion), np.zeros(3), atol=1e-15)

    def test_rejects_non_finite_parameters(self):
        for options in ({"position_sigma": [np.inf, 1., 1.]}, {"gyro_noise": np.nan},
                        {"bias_random_walk": -1.}, {"innovation_gate": 0.},
                        {"acceleration_model_density": -1.},
                        {"acceleration_model_density": float('nan')}):
            with self.assertRaises(ValueError):
                InertialEskf(**options)

    def test_continuous_model_uncertainty_is_independent_of_imu_rate(self):
        duration, density = .2, .3
        expected = np.zeros((6, 6))
        expected[:3, :3] = np.eye(3)*density**2*duration**3/3.
        expected[:3, 3:6] = expected[3:6, :3] = np.eye(3)*density**2*duration**2/2.
        expected[3:6, 3:6] = np.eye(3)*density**2*duration
        for steps in (1, 4, 40):
            filters = [InertialEskf(acceleration_model_density=d) for d in (0., density)]
            for estimator in filters:
                estimator.initialize(np.zeros(3), [0., 0., 0., 1.], np.zeros(3), np.zeros(3))
                for _ in range(steps):
                    estimator.predict([0., 0., GRAVITY], [0., 0., 0.], duration/steps)
            extra = filters[1].covariance[:6, :6]-filters[0].covariance[:6, :6]
            np.testing.assert_allclose(extra, expected, atol=1e-13)


class SensorTimelineTest(unittest.TestCase):
    def test_stationary_calibration_estimates_both_biases(self):
        estimator = calibrated_filter()
        self.assertEqual(estimator.mode, "running")
        np.testing.assert_allclose(estimator.calibrated_accel_bias, [.1, -.2, .3], atol=1e-12)
        np.testing.assert_allclose(estimator.calibrated_gyro_bias, [.005, -.003, .001], atol=1e-12)

    def test_no_attitude_does_not_calibrate_but_initialized_filter_uses_gyro(self):
        estimator = ImuPositionEskf(calibration_seconds=.1, minimum_calibration_samples=5)
        for stamp in np.arange(0., .3, .01):
            estimator.add_imu(stamp, None, [0., 0., GRAVITY], [0., 0., 0.])
        self.assertFalse(estimator.calibrated)
        estimator = calibrated_filter()
        state = estimator.add_imu(.12, None, [.1, -.2, GRAVITY+.3], [.005, -.003, .101])
        self.assertIsNotNone(state)
        self.assertGreater(state[8], 0.)

    def test_motion_restarts_calibration(self):
        estimator = ImuPositionEskf(calibration_seconds=.1, minimum_calibration_samples=5)
        for stamp in np.arange(0., .1, .01):
            estimator.add_imu(stamp, [0., 0., 0., 1.], [0., 0., GRAVITY], [0., 0., 0.])
        estimator.add_imu(.1, [0., 0., 0., 1.], [0., 0., GRAVITY], [.5, 0., 0.])
        self.assertFalse(estimator.calibrated)
        self.assertEqual(estimator.calibration_count, 0)
        self.assertEqual(estimator.calibration_restarts, 1)

    def test_calibration_requires_continuous_imu_samples(self):
        estimator = ImuPositionEskf(calibration_seconds=.2, minimum_calibration_samples=5)
        for stamp in np.arange(0., .1, .01):
            estimator.add_imu(stamp, [0., 0., 0., 1.], [0., 0., GRAVITY], [0., 0., 0.])
        estimator.add_imu(.5, [0., 0., 0., 1.], [0., 0., GRAVITY], [0., 0., 0.])
        self.assertFalse(estimator.calibrated)
        self.assertEqual(estimator.calibration_count, 1)

    def test_delayed_observations_match_chronological_processing(self):
        timely, delayed = calibrated_filter(), calibrated_filter()
        measurements = [(stamp, np.array([.25*(stamp-.11)**2, 0., 0.]))
                        for stamp in [.205, .305, .405, .505, .605]]
        indices = [0, 0]
        for stamp in np.arange(.12, .83, .01):
            while indices[0] < len(measurements) and measurements[indices[0]][0] <= stamp:
                self.assertTrue(timely.add_position(*measurements[indices[0]])[0])
                indices[0] += 1
            for estimator in (timely, delayed):
                estimator.add_imu(stamp, [0., 0., 0., 1.], [.6, -.2, GRAVITY+.3], [.005, -.003, .001])
            while indices[1] < len(measurements) and measurements[indices[1]][0]+.04 <= stamp:
                self.assertTrue(delayed.add_position(*measurements[indices[1]])[0])
                indices[1] += 1
        np.testing.assert_allclose(timely.filter.state, delayed.filter.state, atol=1e-10)
        np.testing.assert_allclose(timely.filter.covariance, delayed.filter.covariance, atol=1e-10)

    def test_imu_gap_requires_fresh_position_to_restart(self):
        estimator = calibrated_filter()
        self.assertIsNone(estimator.add_imu(.5, [0., 0., 0., 1.], [.1, -.2, GRAVITY+.3], [.005, -.003, .001]))
        self.assertFalse(estimator.initialized)
        self.assertEqual(estimator.reset_count, 1)
        self.assertTrue(estimator.add_position(.5, [1., 2., 3.])[0])
        self.assertTrue(estimator.initialized)

    def test_position_timeout_and_clock_reset(self):
        estimator = calibrated_filter(max_position_gap=.15)
        for stamp in np.arange(.12, .29, .01):
            estimator.add_imu(stamp, None, [.1, -.2, GRAVITY+.3], [.005, -.003, .001])
        self.assertFalse(estimator.initialized)
        estimator.add_imu(.01, [0., 0., 0., 1.], [.1, -.2, GRAVITY+.3], [.005, -.003, .001])
        self.assertFalse(estimator.calibrated)

    def test_speed_stale_future_and_timestamp_rejections(self):
        estimator = calibrated_filter()
        self.assertEqual(estimator.add_position(.2, [100., 0., 0.]), (False, "speed"))
        self.assertEqual(estimator.add_position(-1., [0., 0., 0.]), (False, "stale"))
        self.assertEqual(estimator.add_position(1., [0., 0., 0.]), (False, "future"))
        self.assertEqual(estimator.add_position(.1, [0., 0., 0.]), (False, "timestamp"))


if __name__ == "__main__":
    unittest.main()
