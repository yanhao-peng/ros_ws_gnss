"""Right-multiplicative inertial ESKF, FLU body to NWU world, XYZW quaternions.

Nominal state: p(3), v(3), q(4), accelerometer bias(3), gyro bias(3).
Error state: dp, dv, dtheta, dba, dbg (15 dimensions).
The external attitude is used for initialization, not as an independent update.
See https://arxiv.org/abs/1711.02508, sections 5 and 6.
"""

import math

import numpy as np


GRAVITY = 9.80665


def vector(value, size):
    result = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.all(np.isfinite(result)):
        raise ValueError("expected a finite {}-vector".format(size))
    return result.copy()


def skew(value):
    x, y, z = value
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def normalize_quaternion(value):
    result = vector(value, 4)
    norm = np.linalg.norm(result)
    if not math.isfinite(norm) or norm < 1.0e-9:
        raise ValueError("invalid orientation quaternion")
    return result / norm


def quaternion_product(left, right):
    a, aw = left[:3], left[3]
    b, bw = right[:3], right[3]
    return np.r_[aw * b + bw * a + np.cross(a, b), aw * bw - a @ b]


def quaternion_exp(rotation_vector):
    angle = np.linalg.norm(rotation_vector)
    if angle < 1.0e-8:
        return normalize_quaternion(np.r_[rotation_vector * 0.5, 1.0])
    return np.r_[rotation_vector * (math.sin(angle * 0.5) / angle), math.cos(angle * 0.5)]


def quaternion_log(quaternion):
    value = normalize_quaternion(quaternion)
    if value[3] < 0.0:
        value = -value
    length = np.linalg.norm(value[:3])
    if length < 1.0e-10:
        return 2.0 * value[:3]
    return value[:3] * (2.0 * math.atan2(length, value[3]) / length)


def quaternion_difference(reference, value):
    conjugate = np.r_[-reference[:3], reference[3]]
    return quaternion_log(quaternion_product(conjugate, value))


def rotation_matrix(quaternion):
    x, y, z, w = normalize_quaternion(quaternion)
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def right_jacobian(rotation_vector):
    angle = np.linalg.norm(rotation_vector)
    cross = skew(rotation_vector)
    if angle < 1.0e-5:
        return np.eye(3) - 0.5 * cross + (cross @ cross) / 6.0
    return (np.eye(3) - (1.0 - math.cos(angle)) / angle**2 * cross
            + (angle - math.sin(angle)) / angle**3 * (cross @ cross))


def predict_nominal(state, acceleration, angular_velocity, dt):
    """Constant body inputs; midpoint orientation for translational integration."""
    result = state.copy()
    phi = (angular_velocity - state[13:16]) * dt
    midpoint = quaternion_product(state[6:10], quaternion_exp(phi * 0.5))
    world_acceleration = (rotation_matrix(midpoint) @ (acceleration - state[10:13])
                          - np.array([0.0, 0.0, GRAVITY]))
    result[:3] += state[3:6] * dt + 0.5 * world_acceleration * dt**2
    result[3:6] += world_acceleration * dt
    result[6:10] = normalize_quaternion(
        quaternion_product(state[6:10], quaternion_exp(phi)))
    return result


def prediction_matrices(state, acceleration, angular_velocity, dt):
    """Analytic derivative of predict_nominal in the 15-D local error coordinates."""
    phi = (angular_velocity - state[13:16]) * dt
    half_delta = quaternion_exp(phi * 0.5)
    midpoint_rotation = rotation_matrix(quaternion_product(state[6:10], half_delta))
    force_cross = midpoint_rotation @ skew(acceleration - state[10:13])
    acceleration_angle = -force_cross @ rotation_matrix(half_delta).T
    acceleration_gyro_bias = force_cross @ right_jacobian(phi * 0.5) * (dt * 0.5)

    transition = np.eye(15)
    transition[0:3, 3:6] = np.eye(3) * dt
    transition[0:3, 6:9] = acceleration_angle * (0.5 * dt**2)
    transition[3:6, 6:9] = acceleration_angle * dt
    transition[0:3, 9:12] = -midpoint_rotation * (0.5 * dt**2)
    transition[3:6, 9:12] = -midpoint_rotation * dt
    transition[0:3, 12:15] = acceleration_gyro_bias * (0.5 * dt**2)
    transition[3:6, 12:15] = acceleration_gyro_bias * dt
    transition[6:9, 6:9] = rotation_matrix(quaternion_exp(phi)).T
    transition[6:9, 12:15] = -right_jacobian(phi) * dt

    # Accel/gyro parameters are per-sample standard deviations. Bias random
    # walks below are continuous noise densities, discretized with dt.
    noise_input = np.zeros((15, 6))
    noise_input[0:3, 0:3] = -midpoint_rotation * (0.5 * dt**2)
    noise_input[3:6, 0:3] = -midpoint_rotation * dt
    noise_input[0:3, 3:6] = acceleration_gyro_bias * (0.5 * dt**2)
    noise_input[3:6, 3:6] = acceleration_gyro_bias * dt
    noise_input[6:9, 3:6] = -right_jacobian(phi) * dt
    return transition, noise_input


class InertialEskf:
    def __init__(self, position_sigma=(0.03, 0.03, 0.04), acceleration_noise=0.30,
                 gyro_noise=0.015, bias_random_walk=0.002,
                 gyro_bias_random_walk=0.0002, initial_attitude_sigma=0.05,
                 initial_accel_bias_sigma=0.10, initial_gyro_bias_sigma=0.01,
                 innovation_gate=16.27, acceleration_model_density=0.0):
        self.position_sigma = vector(position_sigma, 3)
        if np.any(self.position_sigma <= 0.0):
            raise ValueError("position_sigma must be positive")
        for name, value in locals().copy().items():
            if name in ("self", "position_sigma"):
                continue
            minimum_ok = (float(value) >= 0.0 if name == 'acceleration_model_density'
                          else float(value) > 0.0)
            if not math.isfinite(float(value)) or not minimum_ok:
                raise ValueError("{} must be finite and positive".format(name))
            setattr(self, name, float(value))
        self.measurement_covariance = np.diag(self.position_sigma**2)
        self.measurement_matrix = np.zeros((3, 15))
        self.measurement_matrix[:, :3] = np.eye(3)
        self.state = None
        self.covariance = None
        self.last_nis = None
        self.last_innovation = None

    def initialize(self, position, quaternion, accel_bias, gyro_bias):
        self.state = np.r_[vector(position, 3), np.zeros(3),
                           normalize_quaternion(quaternion),
                           vector(accel_bias, 3), vector(gyro_bias, 3)]
        self.covariance = np.diag(
            [1.0] * 6 + [self.initial_attitude_sigma**2] * 3
            + [self.initial_accel_bias_sigma**2] * 3
            + [self.initial_gyro_bias_sigma**2] * 3)

    def predict(self, acceleration, angular_velocity, dt):
        acceleration, angular_velocity = vector(acceleration, 3), vector(angular_velocity, 3)
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        transition, noise_input = prediction_matrices(
            self.state, acceleration, angular_velocity, dt)
        sample_variances = np.array([self.acceleration_noise**2] * 3
                                    + [self.gyro_noise**2] * 3)
        noise = (noise_input * sample_variances) @ noise_input.T
        noise[9:12, 9:12] += np.eye(3) * self.bias_random_walk**2 * dt
        noise[12:15, 12:15] += np.eye(3) * self.gyro_bias_random_walk**2 * dt
        # Continuous world-acceleration modelling uncertainty, independent of
        # per-sample IMU noise. Exact white-acceleration integration preserves
        # this uncertainty when delayed updates split an IMU replay interval.
        model = np.eye(3) * self.acceleration_model_density**2
        noise[:3, :3] += model * dt**3 / 3.0
        noise[:3, 3:6] += model * dt**2 / 2.0
        noise[3:6, :3] += model * dt**2 / 2.0
        noise[3:6, 3:6] += model * dt
        self.state = predict_nominal(self.state, acceleration, angular_velocity, dt)
        self.covariance = transition @ self.covariance @ transition.T + noise
        self.covariance = (self.covariance + self.covariance.T) * 0.5

    def correct_position(self, position, gate=True):
        innovation = vector(position, 3) - self.state[:3]
        innovation_covariance = self.covariance[:3, :3] + self.measurement_covariance
        solved = np.linalg.solve(innovation_covariance, innovation)
        self.last_nis = float(innovation @ solved)
        self.last_innovation = innovation.copy()
        if gate and self.last_nis > self.innovation_gate:
            return False
        gain = np.linalg.solve(innovation_covariance, self.covariance[:3, :]).T
        error = gain @ innovation
        residual = np.eye(15) - gain @ self.measurement_matrix
        covariance = (residual @ self.covariance @ residual.T
                      + gain @ self.measurement_covariance @ gain.T)
        self.state[:3] += error[:3]
        self.state[3:6] += error[3:6]
        self.state[6:10] = normalize_quaternion(quaternion_product(
            self.state[6:10], quaternion_exp(error[6:9])))
        self.state[10:13] += error[9:12]
        self.state[13:16] += error[12:15]
        reset = np.eye(15)
        reset[6:9, 6:9] = right_jacobian(error[6:9])
        self.covariance = reset @ covariance @ reset.T
        self.covariance = (self.covariance + self.covariance.T) * 0.5
        return True

    def snapshot(self):
        return self.state.copy(), self.covariance.copy()

    def restore(self, snapshot):
        self.state, self.covariance = (item.copy() for item in snapshot)
