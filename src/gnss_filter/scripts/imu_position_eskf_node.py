#!/usr/bin/env python3
"""Read-only ROS adapter for the nonlinear, 15-error-state inertial ESKF."""

import json
import threading

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from gnss_filter.eskf import rotation_matrix, skew
from gnss_filter.eskf_runtime import ImuPositionEskf


class ImuPositionEskfNode:
    def __init__(self):
        defaults = dict(
            calibration_seconds=30.0, minimum_calibration_samples=100,
            max_speed=5.0, max_imu_gap=0.10, max_position_gap=3.0,
            max_position_lag=0.25, orientation_timeout=1.0,
            calibration_max_gyro=0.10, calibration_max_accel_error=1.0,
            calibration_max_rotation=0.10, calibration_max_position_span=0.50,
            calibration_accel_std=0.15, calibration_gyro_std=0.01,
            acceleration_noise=0.30, gyro_noise=0.015, acceleration_model_density=0.0,
            bias_random_walk=0.002, gyro_bias_random_walk=0.0002,
            initial_attitude_sigma=0.05, initial_accel_bias_sigma=0.10,
            initial_gyro_bias_sigma=0.01, innovation_gate=16.27)
        options = {name: rospy.get_param("~" + name, value) for name, value in defaults.items()}
        horizontal = float(rospy.get_param("~position_sigma", 0.03))
        vertical = float(rospy.get_param("~vertical_position_sigma", 0.04))
        options["position_sigma"] = (horizontal, horizontal, vertical)
        self.ekf = ImuPositionEskf(**options)
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.output_topic = rospy.get_param("~output_topic", "/odom_global_eskf")
        self.imu_topic = rospy.get_param("~imu_topic", "/imu_global_001")
        self.position_topic = rospy.get_param("~position_topic", "/odom_global_001")
        self.status_topic = rospy.get_param("~status_topic", "/imu_position_eskf/status")
        self.lock = threading.Lock()
        self.imu_count = self.position_count = self.output_count = 0
        self.numerical_faults = 0
        self.last_mode = self.ekf.mode
        self.publisher = rospy.Publisher(self.output_topic, Odometry, queue_size=50)
        self.status_publisher = rospy.Publisher(self.status_topic, String, queue_size=5, latch=True)
        self.position_subscriber = rospy.Subscriber(
            self.position_topic, Odometry, self.position_callback, queue_size=100)
        self.imu_subscriber = rospy.Subscriber(
            self.imu_topic, Imu, self.imu_callback, queue_size=400)
        self.timer = rospy.Timer(rospy.Duration(1.0), self.status_callback)
        rospy.loginfo("ESKF: imu=%s position=%s output=%s; keep still for %.1f s",
                      self.imu_topic, self.position_topic, self.output_topic,
                      self.ekf.calibration_seconds)

    def _mode_change(self):
        if self.ekf.mode != self.last_mode:
            rospy.loginfo("imu_position_eskf: %s -> %s", self.last_mode, self.ekf.mode)
            self.last_mode = self.ekf.mode

    def _numerical_fault(self, error):
        self.numerical_faults += 1
        self.ekf._reset_runtime()
        rospy.logerr("ESKF stopped after numerical fault: %s", error)

    def position_callback(self, message):
        position = message.pose.pose.position
        with self.lock:
            self.position_count += 1
            # Neither estimator nor adapter transforms arbitrary incoming frames.
            if message.header.frame_id and message.header.frame_id != self.frame_id:
                self.ekf._reject("frame")
                rospy.logwarn_throttle(1.0, "ESKF position frame must match configured frame_id")
                return
            try:
                accepted, reason = self.ekf.add_position(
                    message.header.stamp.to_sec(), (position.x, position.y, position.z))
            except (np.linalg.LinAlgError, FloatingPointError) as error:
                self._numerical_fault(error)
                return
            if not accepted:
                rospy.logwarn_throttle(1.0, "ESKF position rejected (%s)", reason)
            self._mode_change()

    def imu_callback(self, message):
        acceleration, angular_velocity, quaternion = (
            message.linear_acceleration, message.angular_velocity, message.orientation)
        with self.lock:
            self.imu_count += 1
            if (message.angular_velocity_covariance[0] < 0.0
                    or message.linear_acceleration_covariance[0] < 0.0):
                self.ekf.invalid_imu_count += 1
                return
            orientation = ((quaternion.x, quaternion.y, quaternion.z, quaternion.w)
                           if message.orientation_covariance[0] >= 0.0 else None)
            try:
                state = self.ekf.add_imu(
                    message.header.stamp.to_sec(), orientation,
                    (acceleration.x, acceleration.y, acceleration.z),
                    (angular_velocity.x, angular_velocity.y, angular_velocity.z))
                self._mode_change()
                if state is None:
                    return
                if (not np.all(np.isfinite(state))
                        or not np.all(np.isfinite(self.ekf.filter.covariance))
                        or np.any(np.diag(self.ekf.filter.covariance) <= 0.0)):
                    raise FloatingPointError("non-finite state or invalid covariance")
                self.publisher.publish(self.make_output(message))
                self.output_count += 1
            except (np.linalg.LinAlgError, FloatingPointError) as error:
                self._numerical_fault(error)

    def make_output(self, imu):
        state, covariance = self.ekf.filter.state, self.ekf.filter.covariance
        rotation = rotation_matrix(state[6:10])
        output = Odometry()
        output.header.stamp = imu.header.stamp
        output.header.frame_id = self.frame_id
        output.child_frame_id = imu.header.frame_id or "imu_link"
        position, orientation = output.pose.pose.position, output.pose.pose.orientation
        position.x, position.y, position.z = map(float, state[:3])
        orientation.x, orientation.y, orientation.z, orientation.w = map(float, state[6:10])
        # nav_msgs/Odometry twist is in child_frame_id (FLU body), not map.
        body_velocity = rotation.T @ state[3:6]
        velocity = output.twist.twist.linear
        velocity.x, velocity.y, velocity.z = map(float, body_velocity)
        omega = np.array([imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z]) - state[13:16]
        angular = output.twist.twist.angular
        angular.x, angular.y, angular.z = map(float, omega)
        pose_jacobian = np.zeros((6, 15))
        pose_jacobian[:3, :3] = np.eye(3)
        pose_jacobian[3:, 6:9] = rotation
        output.pose.covariance = (pose_jacobian @ covariance @ pose_jacobian.T).ravel().tolist()
        twist_jacobian = np.zeros((6, 15))
        twist_jacobian[:3, 3:6] = rotation.T
        twist_jacobian[:3, 6:9] = skew(body_velocity)
        twist_jacobian[3:, 12:15] = -np.eye(3)
        twist_covariance = twist_jacobian @ covariance @ twist_jacobian.T
        twist_covariance[3:, 3:] += np.eye(3) * self.ekf.filter.gyro_noise**2
        output.twist.covariance = twist_covariance.ravel().tolist()
        return output

    def status_callback(self, _event):
        with self.lock:
            status = dict(
                model="inertial_eskf_15", mode=self.ekf.mode,
                acceleration_model_density=self.ekf.filter.acceleration_model_density,
                calibration_progress=self.ekf.calibration_progress(),
                calibration_restarts=self.ekf.calibration_restarts,
                imu_messages=self.imu_count, position_messages=self.position_count,
                accepted_positions=self.ekf.accepted_position_count,
                rejected_positions=self.ekf.rejected_position_count,
                invalid_imu_messages=self.ekf.invalid_imu_count,
                outputs=self.output_count, resets=self.ekf.reset_count,
                numerical_faults=self.numerical_faults,
                last_rejection=self.ekf.last_rejection,
                position_nis=self.ekf.filter.last_nis)
            if self.ekf.calibrated:
                status["calibrated_accelerometer_bias_mps2"] = self.ekf.calibrated_accel_bias.tolist()
                status["calibrated_gyro_bias_radps"] = self.ekf.calibrated_gyro_bias.tolist()
            if self.ekf.initialized:
                state = self.ekf.filter.state
                status["accelerometer_bias_body_mps2"] = state[10:13].tolist()
                status["gyro_bias_body_radps"] = state[13:16].tolist()
                status["velocity_world_mps"] = state[3:6].tolist()
                status["quaternion_norm"] = float(np.linalg.norm(state[6:10]))
                status["covariance_diagonal"] = np.diag(self.ekf.filter.covariance).tolist()
            self.status_publisher.publish(String(data=json.dumps(status, sort_keys=True)))


def main():
    rospy.init_node("imu_position_eskf")
    try:
        ImuPositionEskfNode()
    except (TypeError, ValueError) as error:
        rospy.logfatal("Invalid ESKF configuration: %s", error)
        return
    rospy.spin()


if __name__ == "__main__":
    main()
