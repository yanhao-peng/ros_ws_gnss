#!/usr/bin/env python3
"""Real-time IMU + local-position EKF for ROS Noetic.

The node predicts at the IMU rate and corrects from local Odometry position.
It deliberately publishes to a separate topic so it can be validated before
being connected to the flight-control input.
"""

import json
import math
import threading

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String


GRAVITY = 9.80665


def quaternion_matrix_xyzw(quaternion):
    """Return the body-to-world rotation matrix for an x/y/z/w quaternion."""
    x, y, z, w = quaternion
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if not math.isfinite(norm) or norm < 1.0e-9:
        raise ValueError("invalid IMU orientation quaternion")
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


class ImuPositionEkf:
    """Nine-state position, velocity, and residual-acceleration-bias EKF."""

    def __init__(
        self,
        calibration_seconds=30.0,
        minimum_calibration_samples=100,
        max_speed=5.0,
        position_sigma=(0.03, 0.03, 0.04),
        acceleration_noise=0.30,
        bias_random_walk=0.002,
        max_imu_gap=0.10,
        max_position_gap=3.0,
        max_position_lag=0.25,
    ):
        numeric_positive = {
            "calibration_seconds": calibration_seconds,
            "minimum_calibration_samples": minimum_calibration_samples,
            "max_speed": max_speed,
            "acceleration_noise": acceleration_noise,
            "bias_random_walk": bias_random_walk,
            "max_imu_gap": max_imu_gap,
            "max_position_gap": max_position_gap,
            "max_position_lag": max_position_lag,
        }
        for name, value in numeric_positive.items():
            if not math.isfinite(float(value)) or float(value) <= 0.0:
                raise ValueError("{} must be finite and greater than zero".format(name))

        self.calibration_seconds = float(calibration_seconds)
        self.minimum_calibration_samples = int(minimum_calibration_samples)
        self.max_speed = float(max_speed)
        self.position_sigma = np.asarray(position_sigma, dtype=float)
        if self.position_sigma.shape != (3,) or not np.all(self.position_sigma > 0.0):
            raise ValueError("position_sigma must contain three positive values")
        self.acceleration_noise = float(acceleration_noise)
        self.bias_random_walk = float(bias_random_walk)
        self.max_imu_gap = float(max_imu_gap)
        self.max_position_gap = float(max_position_gap)
        self.max_position_lag = float(max_position_lag)

        self.measurement_matrix = np.zeros((3, 9))
        self.measurement_matrix[:, 0:3] = np.eye(3)
        self.measurement_covariance = np.diag(np.square(self.position_sigma))
        self.identity = np.eye(9)
        self.reset_count = 0
        self.rejected_position_count = 0
        self.accepted_position_count = 0
        self._reset_calibration()

    def _reset_calibration(self):
        self.calibration_start_stamp = None
        self.calibration_sum = np.zeros(3)
        self.calibration_count = 0
        self.body_acceleration_bias = None
        self.pending_position = None
        self._reset_runtime(count=False)

    def _reset_runtime(self, count=True):
        self.state = None
        self.covariance = None
        self.last_imu_stamp = None
        self.last_position_update_stamp = None
        self.last_valid_position = None
        self.last_valid_position_stamp = None
        if count:
            self.reset_count += 1

    @property
    def calibrated(self):
        return self.body_acceleration_bias is not None

    @property
    def initialized(self):
        return self.state is not None

    @property
    def mode(self):
        if not self.calibrated:
            return "calibrating"
        if not self.initialized:
            return "waiting_for_position"
        return "running"

    def calibration_progress(self, stamp=None):
        if self.calibrated:
            return 1.0
        if self.calibration_start_stamp is None or stamp is None:
            return 0.0
        return min(
            1.0,
            max(
                0.0,
                (stamp - self.calibration_start_stamp) / self.calibration_seconds,
            ),
        )

    def _initialize_from_position(self, stamp, position):
        self.state = np.zeros(9)
        self.state[0:3] = position
        self.covariance = np.diag([1.0] * 3 + [1.0] * 3 + [0.05] * 3)
        self.last_position_update_stamp = stamp
        self.last_valid_position = position.copy()
        self.last_valid_position_stamp = stamp

    def _calibrate(self, stamp, rotation, body_acceleration):
        if self.calibration_start_stamp is None:
            self.calibration_start_stamp = stamp
        elif stamp <= self.calibration_start_stamp:
            self._reset_calibration()
            self.calibration_start_stamp = stamp

        gravity_world = np.array([0.0, 0.0, GRAVITY])
        expected_body_gravity = rotation.T @ gravity_world
        self.calibration_sum += body_acceleration - expected_body_gravity
        self.calibration_count += 1

        elapsed = stamp - self.calibration_start_stamp
        if (
            elapsed >= self.calibration_seconds
            and self.calibration_count >= self.minimum_calibration_samples
        ):
            self.body_acceleration_bias = self.calibration_sum / float(
                self.calibration_count
            )
            self.last_imu_stamp = stamp
            if self.pending_position is not None:
                position_stamp, position = self.pending_position
                self._initialize_from_position(position_stamp, position)
                self.pending_position = None

    def add_imu(self, stamp, quaternion, body_acceleration):
        """Consume one IMU sample and return the predicted state, if available."""
        stamp = float(stamp)
        body_acceleration = np.asarray(body_acceleration, dtype=float)
        if (
            not math.isfinite(stamp)
            or body_acceleration.shape != (3,)
            or not np.all(np.isfinite(body_acceleration))
        ):
            return None
        try:
            rotation = quaternion_matrix_xyzw(quaternion)
        except ValueError:
            return None

        if not self.calibrated:
            self._calibrate(stamp, rotation, body_acceleration)
            return None

        if self.last_imu_stamp is None:
            self.last_imu_stamp = stamp
            return None
        elapsed = stamp - self.last_imu_stamp
        if elapsed <= 0.0:
            self.reset_count += 1
            self._reset_calibration()
            self._calibrate(stamp, rotation, body_acceleration)
            return None
        self.last_imu_stamp = stamp
        if elapsed > self.max_imu_gap:
            self._reset_runtime()
            self.last_imu_stamp = stamp
            return None
        if not self.initialized:
            return None
        if (
            self.last_position_update_stamp is None
            or stamp - self.last_position_update_stamp > self.max_position_gap
        ):
            self._reset_runtime()
            self.last_imu_stamp = stamp
            return None

        gravity_world = np.array([0.0, 0.0, GRAVITY])
        world_acceleration = (
            rotation @ (body_acceleration - self.body_acceleration_bias)
            - gravity_world
        )
        corrected_acceleration = world_acceleration - self.state[6:9]

        transition = np.eye(9)
        transition[0:3, 3:6] = np.eye(3) * elapsed
        transition[0:3, 6:9] = -np.eye(3) * (0.5 * elapsed * elapsed)
        transition[3:6, 6:9] = -np.eye(3) * elapsed
        self.state[0:3] += (
            self.state[3:6] * elapsed
            + 0.5 * corrected_acceleration * elapsed * elapsed
        )
        self.state[3:6] += corrected_acceleration * elapsed

        acceleration_input = np.zeros((9, 3))
        acceleration_input[0:3] = np.eye(3) * (0.5 * elapsed * elapsed)
        acceleration_input[3:6] = np.eye(3) * elapsed
        process_noise = (
            acceleration_input
            @ (np.eye(3) * self.acceleration_noise ** 2)
            @ acceleration_input.T
        )
        process_noise[6:9, 6:9] += (
            np.eye(3) * self.bias_random_walk ** 2 * elapsed
        )
        self.covariance = (
            transition @ self.covariance @ transition.T + process_noise
        )
        return self.state.copy()

    def add_position(self, stamp, position):
        """Correct from a position measurement. Return (accepted, reason)."""
        stamp = float(stamp)
        position = np.asarray(position, dtype=float)
        if (
            not math.isfinite(stamp)
            or position.shape != (3,)
            or not np.all(np.isfinite(position))
        ):
            self.rejected_position_count += 1
            return False, "non_finite"

        if not self.calibrated:
            self.pending_position = (stamp, position.copy())
            return True, "buffered_during_calibration"

        if (
            self.last_imu_stamp is not None
            and self.last_imu_stamp - stamp > self.max_position_lag
        ):
            self.rejected_position_count += 1
            return False, "stale"

        if self.last_valid_position is not None:
            elapsed = stamp - self.last_valid_position_stamp
            if elapsed <= 0.0:
                self.rejected_position_count += 1
                return False, "timestamp"
            implied_speed = np.linalg.norm(position - self.last_valid_position) / elapsed
            if not math.isfinite(implied_speed) or implied_speed > self.max_speed:
                self.rejected_position_count += 1
                return False, "speed"

        if not self.initialized:
            self._initialize_from_position(stamp, position)
        else:
            innovation = position - self.measurement_matrix @ self.state
            innovation_covariance = (
                self.measurement_matrix
                @ self.covariance
                @ self.measurement_matrix.T
                + self.measurement_covariance
            )
            gain = (
                self.covariance
                @ self.measurement_matrix.T
                @ np.linalg.inv(innovation_covariance)
            )
            self.state += gain @ innovation
            residual_operator = self.identity - gain @ self.measurement_matrix
            self.covariance = (
                residual_operator @ self.covariance @ residual_operator.T
                + gain @ self.measurement_covariance @ gain.T
            )
            self.last_position_update_stamp = stamp
            self.last_valid_position = position.copy()
            self.last_valid_position_stamp = stamp

        self.accepted_position_count += 1
        return True, "accepted"


def copy_covariance_block(destination, source, row_offset=0, column_offset=0):
    """Copy a 3x3 covariance into a flattened ROS 6x6 covariance array."""
    for row in range(3):
        for column in range(3):
            destination[(row + row_offset) * 6 + column + column_offset] = float(
                source[row, column]
            )


class ImuPositionEkfNode:
    def __init__(self):
        self.imu_topic = rospy.get_param("~imu_topic", "/imu_global_001")
        self.position_topic = rospy.get_param(
            "~position_topic", "/odom_global_001"
        )
        self.output_topic = rospy.get_param("~output_topic", "/odom_global_ekf")
        self.status_topic = rospy.get_param(
            "~status_topic", "/imu_position_ekf/status"
        )
        self.default_frame_id = rospy.get_param("~frame_id", "map")

        horizontal_sigma = float(rospy.get_param("~position_sigma", 0.03))
        vertical_sigma = float(
            rospy.get_param("~vertical_position_sigma", 0.04)
        )
        self.ekf = ImuPositionEkf(
            calibration_seconds=float(
                rospy.get_param("~calibration_seconds", 30.0)
            ),
            minimum_calibration_samples=int(
                rospy.get_param("~minimum_calibration_samples", 100)
            ),
            max_speed=float(rospy.get_param("~max_speed", 5.0)),
            position_sigma=(horizontal_sigma, horizontal_sigma, vertical_sigma),
            acceleration_noise=float(rospy.get_param("~acceleration_noise", 0.30)),
            bias_random_walk=float(rospy.get_param("~bias_random_walk", 0.002)),
            max_imu_gap=float(rospy.get_param("~max_imu_gap", 0.10)),
            max_position_gap=float(rospy.get_param("~max_position_gap", 3.0)),
            max_position_lag=float(rospy.get_param("~max_position_lag", 0.25)),
        )

        self.lock = threading.Lock()
        self.latest_odom = None
        self.latest_imu = None
        self.imu_count = 0
        self.position_count = 0
        self.output_count = 0
        self.last_mode = self.ekf.mode

        self.output_pub = rospy.Publisher(
            self.output_topic, Odometry, queue_size=50
        )
        self.status_pub = rospy.Publisher(
            self.status_topic, String, queue_size=5, latch=True
        )
        self.imu_sub = rospy.Subscriber(
            self.imu_topic, Imu, self.imu_callback, queue_size=400
        )
        self.position_sub = rospy.Subscriber(
            self.position_topic, Odometry, self.position_callback, queue_size=100
        )
        self.status_timer = rospy.Timer(rospy.Duration(1.0), self.status_callback)
        rospy.loginfo(
            "imu_position_ekf started: imu=%s position=%s output=%s; keep still for %.1f s",
            self.imu_topic,
            self.position_topic,
            self.output_topic,
            self.ekf.calibration_seconds,
        )

    def _log_mode_change(self):
        mode = self.ekf.mode
        if mode == self.last_mode:
            return
        rospy.loginfo("imu_position_ekf state: %s -> %s", self.last_mode, mode)
        if mode == "running":
            rospy.loginfo(
                "accelerometer bias calibrated: [%.6f, %.6f, %.6f] m/s^2",
                *self.ekf.body_acceleration_bias
            )
        self.last_mode = mode

    def position_callback(self, msg):
        position = msg.pose.pose.position
        with self.lock:
            self.position_count += 1
            accepted, reason = self.ekf.add_position(
                msg.header.stamp.to_sec(), (position.x, position.y, position.z)
            )
            if accepted:
                self.latest_odom = msg
            else:
                rospy.logwarn_throttle(1.0, "EKF position rejected (%s)", reason)
            self._log_mode_change()

    def imu_callback(self, msg):
        quaternion = msg.orientation
        acceleration = msg.linear_acceleration
        with self.lock:
            self.imu_count += 1
            self.latest_imu = msg
            state = self.ekf.add_imu(
                msg.header.stamp.to_sec(),
                (quaternion.x, quaternion.y, quaternion.z, quaternion.w),
                (acceleration.x, acceleration.y, acceleration.z),
            )
            self._log_mode_change()
            if state is None:
                return
            self.output_pub.publish(self._make_output(msg))
            self.output_count += 1

    def _make_output(self, imu):
        output = Odometry()
        output.header.stamp = imu.header.stamp
        output.header.frame_id = (
            self.latest_odom.header.frame_id
            if self.latest_odom is not None and self.latest_odom.header.frame_id
            else self.default_frame_id
        )
        if self.latest_odom is not None:
            output.child_frame_id = self.latest_odom.child_frame_id

        output.pose.pose.position.x = self.ekf.state[0]
        output.pose.pose.position.y = self.ekf.state[1]
        output.pose.pose.position.z = self.ekf.state[2]
        output.pose.pose.orientation = imu.orientation
        output.twist.twist.linear.x = self.ekf.state[3]
        output.twist.twist.linear.y = self.ekf.state[4]
        output.twist.twist.linear.z = self.ekf.state[5]
        output.twist.twist.angular = imu.angular_velocity

        copy_covariance_block(
            output.pose.covariance, self.ekf.covariance[0:3, 0:3]
        )
        orientation_covariance = np.asarray(imu.orientation_covariance).reshape(3, 3)
        if imu.orientation_covariance[0] >= 0.0:
            copy_covariance_block(
                output.pose.covariance, orientation_covariance, 3, 3
            )
        copy_covariance_block(
            output.twist.covariance, self.ekf.covariance[3:6, 3:6]
        )
        angular_covariance = np.asarray(imu.angular_velocity_covariance).reshape(3, 3)
        if imu.angular_velocity_covariance[0] >= 0.0:
            copy_covariance_block(
                output.twist.covariance, angular_covariance, 3, 3
            )
        return output

    def status_callback(self, _event):
        with self.lock:
            stamp = (
                self.latest_imu.header.stamp.to_sec() if self.latest_imu else None
            )
            status = {
                "mode": self.ekf.mode,
                "calibration_progress": self.ekf.calibration_progress(stamp),
                "imu_messages": self.imu_count,
                "position_messages": self.position_count,
                "accepted_positions": self.ekf.accepted_position_count,
                "rejected_positions": self.ekf.rejected_position_count,
                "outputs": self.output_count,
                "resets": self.ekf.reset_count,
            }
            if self.ekf.calibrated:
                status["body_acceleration_bias_mps2"] = (
                    self.ekf.body_acceleration_bias.tolist()
                )
            self.status_pub.publish(String(data=json.dumps(status, sort_keys=True)))


def main():
    rospy.init_node("imu_position_ekf")
    try:
        ImuPositionEkfNode()
    except (TypeError, ValueError) as exc:
        rospy.logfatal("Invalid imu_position_ekf configuration: %s", exc)
        return
    rospy.spin()


if __name__ == "__main__":
    main()
