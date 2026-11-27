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

    def test_eskf_attitude_covariance_and_numerical_faults_are_checked(self):
        snapshot = {
            "status": {"mode": "running", "model": "inertial_eskf_15",
                       "numerical_faults": 1, "invalid_imu_messages": 2,
                       "quaternion_norm": .9, "covariance_diagonal": [1.] * 14},
            "output_rate_hz": 200., "non_monotonic_stamps": 0, "invalid_outputs": 0,
        }
        self.assertEqual(len(MODULE.evaluate(snapshot, 150., 0, 0)), 4)
        snapshot["status"].update(numerical_faults=0, invalid_imu_messages=0,
                                  quaternion_norm=1., covariance_diagonal=[1.] * 15)
        self.assertEqual(MODULE.evaluate(snapshot, 150., 0, 0), [])

    def test_output_with_invalid_orientation_is_rejected(self):
        message = MODULE.Odometry()
        message.header.stamp = MODULE.rospy.Time.from_sec(1.)
        message.pose.pose.orientation.w = 1.
        for axis in (0, 7, 14):
            message.pose.covariance[axis] = .1
            message.twist.covariance[axis] = .1
        check = MODULE.LiveCheck()
        check.receive_odom(message)
        self.assertEqual(check.snapshot()["invalid_outputs"], 0)
        message.pose.pose.orientation.x = float("nan")
        check.receive_odom(message)
        self.assertEqual(check.snapshot()["invalid_outputs"], 1)


if __name__ == "__main__":
    unittest.main()
