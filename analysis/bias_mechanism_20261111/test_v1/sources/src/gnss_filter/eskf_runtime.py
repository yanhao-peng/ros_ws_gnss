"""Stationary calibration, fault handling and fixed-lag position updates."""

from collections import deque
import math

import numpy as np

from .eskf import (GRAVITY, InertialEskf, normalize_quaternion,
                   quaternion_difference, rotation_matrix, vector)


class ImuPositionEskf:
    def __init__(self, calibration_seconds=30.0, minimum_calibration_samples=100,
                 max_speed=5.0, max_imu_gap=0.10, max_position_gap=3.0,
                 max_position_lag=0.25, orientation_timeout=1.0,
                 calibration_max_gyro=0.10, calibration_max_accel_error=1.0,
                 calibration_max_rotation=0.10, calibration_max_position_span=0.50,
                 calibration_accel_std=0.15, calibration_gyro_std=0.01,
                 **filter_options):
        options = locals().copy()
        for name, value in options.items():
            if name in ("self", "filter_options", "options"):
                continue
            if not math.isfinite(float(value)) or float(value) <= 0.0:
                raise ValueError("{} must be finite and positive".format(name))
            setattr(self, name, float(value))
        if int(minimum_calibration_samples) != minimum_calibration_samples:
            raise ValueError("minimum_calibration_samples must be an integer")
        self.minimum_calibration_samples = int(minimum_calibration_samples)
        self.filter = InertialEskf(**filter_options)
        self.reset_count = 0
        self.calibration_restarts = 0
        self.accepted_position_count = 0
        self.rejected_position_count = 0
        self.invalid_imu_count = 0
        self.last_rejection = None
        self._reset_calibration()

    @property
    def calibrated(self):
        return self.calibrated_accel_bias is not None

    @property
    def initialized(self):
        return self.filter.state is not None

    @property
    def mode(self):
        return "running" if self.initialized else (
            "waiting_for_position" if self.calibrated else "calibrating")

    def _reset_runtime(self, count=True):
        self.filter.state = None
        self.filter.covariance = None
        self.history = deque()
        self.pending_positions = deque()
        self.last_valid_position = None
        self.last_valid_position_stamp = None
        self.last_position_update_stamp = None
        if count:
            self.reset_count += 1

    def _reset_calibration(self):
        self.calibrated_accel_bias = None
        self.calibrated_gyro_bias = None
        self.last_imu_stamp = None
        self.latest_quaternion = None
        self.latest_quaternion_stamp = None
        self.pending_initial_position = None
        self._clear_calibration_window()
        self._reset_runtime(count=False)

    def _clear_calibration_window(self):
        self.calibration_start_stamp = None
        self.calibration_quaternion = None
        self.calibration_position = None
        self.accel_mean = np.zeros(3)
        self.gyro_mean = np.zeros(3)
        self.accel_m2 = np.zeros(3)
        self.gyro_m2 = np.zeros(3)
        self.calibration_count = 0

    def calibration_progress(self):
        if self.calibrated:
            return 1.0
        if self.calibration_start_stamp is None or self.last_imu_stamp is None:
            return 0.0
        return min(1.0, (self.last_imu_stamp - self.calibration_start_stamp)
                   / self.calibration_seconds)

    def _calibrate(self, stamp, quaternion, acceleration, angular_velocity):
        if quaternion is None:
            self._clear_calibration_window()
            return
        moving = (np.linalg.norm(angular_velocity) > self.calibration_max_gyro
                  or abs(np.linalg.norm(acceleration) - GRAVITY)
                  > self.calibration_max_accel_error)
        if self.calibration_quaternion is not None:
            moving |= (np.linalg.norm(quaternion_difference(
                self.calibration_quaternion, quaternion)) > self.calibration_max_rotation)
        if moving:
            self.calibration_restarts += 1
            self._clear_calibration_window()
            return
        if self.calibration_start_stamp is None:
            self.calibration_start_stamp = stamp
            self.calibration_quaternion = quaternion.copy()
            if self.pending_initial_position is not None:
                self.calibration_position = self.pending_initial_position[1].copy()
        residual = acceleration - rotation_matrix(quaternion).T @ np.array([0., 0., GRAVITY])
        self.calibration_count += 1
        for sample, mean, m2 in ((residual, self.accel_mean, self.accel_m2),
                                 (angular_velocity, self.gyro_mean, self.gyro_m2)):
            delta = sample - mean
            mean += delta / self.calibration_count
            m2 += delta * (sample - mean)
        if (stamp - self.calibration_start_stamp < self.calibration_seconds
                or self.calibration_count < self.minimum_calibration_samples):
            return
        accel_std = np.sqrt(self.accel_m2 / max(1, self.calibration_count - 1))
        gyro_std = np.sqrt(self.gyro_m2 / max(1, self.calibration_count - 1))
        if np.max(accel_std) > self.calibration_accel_std or np.max(gyro_std) > self.calibration_gyro_std:
            self.calibration_restarts += 1
            self._clear_calibration_window()
            return
        self.calibrated_accel_bias = self.accel_mean.copy()
        self.calibrated_gyro_bias = self.gyro_mean.copy()
        self._try_initialize()

    def _try_initialize(self):
        if (not self.calibrated or self.pending_initial_position is None
                or self.latest_quaternion is None or self.last_imu_stamp is None):
            return False
        stamp, position = self.pending_initial_position
        if (abs(self.last_imu_stamp - stamp) > self.max_position_lag
                or stamp > self.last_imu_stamp
                or self.last_imu_stamp - self.latest_quaternion_stamp > self.orientation_timeout):
            return False
        self.filter.initialize(position, self.latest_quaternion,
                               self.calibrated_accel_bias, self.calibrated_gyro_bias)
        self.last_valid_position = position.copy()
        self.last_valid_position_stamp = stamp
        self.last_position_update_stamp = stamp
        self.accepted_position_count += 1
        self.pending_initial_position = None
        return True

    def _reject(self, reason):
        self.rejected_position_count += 1
        self.last_rejection = reason
        return False, reason

    def _record_position(self, stamp, position):
        self.last_valid_position = position.copy()
        self.last_valid_position_stamp = stamp
        self.last_position_update_stamp = stamp
        self.accepted_position_count += 1

    def _integrate_record(self, record, measurements, candidate=None):
        cursor = record["start"]
        for measurement in measurements:
            stamp, position = measurement
            if stamp > cursor + 1.0e-10:
                self.filter.predict(record["acceleration"], record["angular_velocity"], stamp-cursor)
            cursor = max(stamp, cursor)
            if not self.filter.correct_position(position, gate=measurement is candidate):
                return False
        if record["end"] > cursor + 1.0e-10:
            self.filter.predict(record["acceleration"], record["angular_velocity"], record["end"]-cursor)
        return True

    def _correct_delayed(self, stamp, position):
        """Rewind to measurement time, then replay stored IMU intervals to now."""
        candidate = (stamp, position.copy())
        current = self.filter.snapshot()
        records = list(self.history)
        index = next((i for i, record in enumerate(records)
                      if record["start"]-1.0e-10 <= stamp <= record["end"]+1.0e-10), None)
        if index is None:
            if abs(stamp-self.last_imu_stamp) < 1.0e-9:
                return self.filter.correct_position(position)
            return False
        self.filter.restore(records[index]["before"])
        updates = []
        for offset, record in enumerate(records[index:]):
            measurements = list(record["measurements"])
            if offset == 0:
                measurements.append(candidate)
                measurements.sort(key=lambda item: item[0])
            before = self.filter.snapshot()
            if not self._integrate_record(record, measurements, candidate):
                self.filter.restore(current)
                return False
            updates.append((record, measurements, before))
        for record, measurements, before in updates:
            record["measurements"], record["before"] = measurements, before
        return True

    def add_position(self, stamp, position):
        try:
            stamp, position = float(stamp), vector(position, 3)
        except (ValueError, TypeError, OverflowError):
            return self._reject("non_finite")
        if not math.isfinite(stamp):
            return self._reject("non_finite")
        if not self.calibrated:
            self.pending_initial_position = (stamp, position)
            if (self.calibration_position is not None
                    and np.linalg.norm(position-self.calibration_position) > self.calibration_max_position_span):
                self.calibration_restarts += 1
                self._clear_calibration_window()
            return True, "buffered_during_calibration"
        if self.last_imu_stamp is not None:
            lag = self.last_imu_stamp-stamp
            if lag > self.max_position_lag:
                return self._reject("stale")
            if lag < -self.max_position_lag:
                return self._reject("future")
        reference = ((self.last_valid_position_stamp, self.last_valid_position)
                     if self.last_valid_position is not None else None)
        if self.pending_positions:
            reference = self.pending_positions[-1]
        if reference is not None:
            elapsed = stamp-reference[0]
            if elapsed <= 0.0:
                return self._reject("timestamp")
            if np.linalg.norm(position-reference[1])/elapsed > self.max_speed:
                return self._reject("speed")
        if not self.initialized:
            self.pending_initial_position = (stamp, position)
            return True, "initialized" if self._try_initialize() else "waiting_for_imu"
        if stamp > self.last_imu_stamp:
            self.pending_positions.append((stamp, position))
            return True, "queued"
        if not self._correct_delayed(stamp, position):
            return self._reject("innovation_or_history")
        self._record_position(stamp, position)
        return True, "accepted"

    def add_imu(self, stamp, quaternion, acceleration, angular_velocity):
        try:
            stamp = float(stamp)
            acceleration, angular_velocity = vector(acceleration, 3), vector(angular_velocity, 3)
            if not math.isfinite(stamp):
                raise ValueError("invalid timestamp")
        except (ValueError, TypeError, OverflowError):
            self.invalid_imu_count += 1
            return None
        try:
            quaternion = normalize_quaternion(quaternion) if quaternion is not None else None
        except (ValueError, TypeError, OverflowError):
            quaternion = None
        previous_stamp = self.last_imu_stamp
        if previous_stamp is not None and stamp <= previous_stamp:
            self.reset_count += 1
            self._reset_calibration()
            previous_stamp = None
        self.last_imu_stamp = stamp
        if quaternion is not None:
            self.latest_quaternion, self.latest_quaternion_stamp = quaternion, stamp
        if not self.calibrated:
            if previous_stamp is not None and stamp-previous_stamp > self.max_imu_gap:
                self.calibration_restarts += 1
                self._clear_calibration_window()
            self._calibrate(stamp, quaternion, acceleration, angular_velocity)
            return None
        if previous_stamp is None or stamp-previous_stamp > self.max_imu_gap:
            self._reset_runtime()
            self.pending_initial_position = None
            return None
        if not self.initialized:
            self._try_initialize()
            return None
        if stamp-self.last_position_update_stamp > self.max_position_gap:
            self._reset_runtime()
            self.pending_initial_position = None
            return None
        record = dict(start=previous_stamp, end=stamp, acceleration=acceleration,
                      angular_velocity=angular_velocity, measurements=[], before=self.filter.snapshot())
        cursor = previous_stamp
        while self.pending_positions and self.pending_positions[0][0] <= stamp:
            measurement = self.pending_positions.popleft()
            position_stamp, position = measurement
            if position_stamp > cursor + 1.0e-10:
                self.filter.predict(acceleration, angular_velocity, position_stamp-cursor)
            cursor = max(cursor, position_stamp)
            if self.filter.correct_position(position):
                record["measurements"].append(measurement)
                self._record_position(position_stamp, position)
            else:
                self._reject("innovation")
        if stamp > cursor + 1.0e-10:
            self.filter.predict(acceleration, angular_velocity, stamp-cursor)
        self.history.append(record)
        cutoff = stamp-self.max_position_lag
        while len(self.history) > 1 and self.history[0]["end"] < cutoff:
            self.history.popleft()
        return self.filter.state.copy()
