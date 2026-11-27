"""ESKF position feedback through the FCU's existing position-target interface."""

import math

import numpy as np

from .eskf import vector


class FeedbackUnavailable(RuntimeError):
    pass


class EskfPositionFeedback:
    def __init__(self, landing_voltage=5.1, takeoff_height=1.0,
                 max_position_sigma=0.25, max_horizontal_correction=0.50,
                 max_vertical_correction=0.25, feedback_mode='eskf'):
        if feedback_mode not in ('fcu', 'legacy_kf', 'eskf'):
            raise ValueError('feedback_mode must be fcu, legacy_kf or eskf')
        for name, value in locals().copy().items():
            if name in ("self", "feedback_mode"):
                continue
            if not math.isfinite(value) or value <= 0.:
                raise ValueError("{} must be finite and positive".format(name))
            setattr(self, name, float(value))
        self.feedback_mode = feedback_mode
        if not .7 <= takeoff_height <= 1.3:
            raise ValueError("current bridge supports 0.7-1.3 m experimental height")
        self.raw = self.fused = self.battery = self.estimator = self.gnss = None
        self.stage = "idle"
        self.origin = self.raw_origin = self.desired = None
        self.reason = "waiting_for_feedback"

    def selected_feedback(self):
        return self.raw if self.feedback_mode == 'fcu' else self.fused

    @property
    def feedback_max_age(self):
        return .30 if self.feedback_mode == 'fcu' else .15

    def set_position(self, source, now, position, variance=None):
        position = vector(position, 3)
        if source == "raw":
            self.raw = (now, position)
        elif source == "fused":
            variance = vector(variance, 3)
            if np.any(variance <= 0.):
                raise ValueError("invalid position covariance")
            self.fused = (now, position, variance)
        else:
            raise ValueError("unknown position source")

    def checked_feedback(self, now):
        required = [(self.raw, .30, 'raw_position'),
                    (self.battery, 2., 'battery'), (self.gnss, 2., 'gnss')]
        if self.feedback_mode != 'fcu':
            required.extend([(self.fused, .15, 'eskf_position' if self.feedback_mode == 'eskf' else 'legacy_kf_position'),
                             (self.estimator, 2.5, 'eskf_status' if self.feedback_mode == 'eskf' else 'legacy_kf_status')])
        for item, age, label in required:
            if item is None or not 0. <= now-item[0] <= age:
                raise FeedbackUnavailable("missing_or_stale_"+label)
        # Vendor GLOBAL_POSITION_INT.hdg reports fix_type + stationary flag.
        # The flag clears above 0.1 m/s: state 1 remains a valid moving fix.
        # State 2 is still required before starting a new flight session.
        minimum_fix = 1 if self.stage == "active" else 2
        if self.gnss[1] < minimum_fix or self.gnss[2] < 10:
            raise FeedbackUnavailable("gnss_fix_not_ready")
        if self.feedback_mode != 'fcu':
            status = self.estimator[1]
            valid_model = (status.get('model') == 'inertial_eskf_15' if self.feedback_mode == 'eskf'
                           else status.get('model') in (None, 'imu_position_ekf_9'))
            valid_calibration = (self.feedback_mode == 'eskf' or
                                 status.get('calibration_progress', 0.) >= 1.)
            if (not valid_model or not valid_calibration or status.get('mode') != 'running'
                    or status.get('numerical_faults', 0)):
                raise FeedbackUnavailable('eskf_not_running' if self.feedback_mode == 'eskf' else 'legacy_kf_not_running')
            if np.max(self.fused[2]) > self.max_position_sigma**2:
                raise FeedbackUnavailable('eskf_position_uncertain' if self.feedback_mode == 'eskf' else 'legacy_kf_position_uncertain')
        voltage = self.battery[1]
        if not math.isfinite(voltage) or voltage <= self.landing_voltage:
            raise FeedbackUnavailable("battery_at_or_below_{:.1f}V".format(self.landing_voltage))
        correction = (np.zeros(3) if self.feedback_mode == 'fcu' else self.raw[1]-self.fused[1])
        if (np.linalg.norm(correction[:2]) > self.max_horizontal_correction
                or abs(correction[2]) > self.max_vertical_correction):
            raise FeedbackUnavailable("raw_eskf_disagreement")
        return correction

    def prepare_takeoff(self, now):
        if self.stage not in ("idle", "landed"):
            raise FeedbackUnavailable("flight_session_already_active")
        self.checked_feedback(now)
        self.origin = self.selected_feedback()[1].copy()
        self.raw_origin = self.raw[1].copy()
        self.desired = self.origin + np.array([0., 0., self.takeoff_height])
        # The vendor bridge validates absolute Z, so ensure the configured hold
        # is representable before any arm/takeoff request can be made.
        self.command(now)
        self.reason = "ready"

    def set_target(self, now, target):
        if self.stage != "active":
            raise FeedbackUnavailable("no_active_flight_session")
        target = vector(target, 3)
        if (np.linalg.norm((target-self.origin)[:2]) > 8.0
                or not .7 <= target[2]-self.origin[2] <= 1.3):
            raise FeedbackUnavailable("target_outside_experiment_bounds")
        previous = self.desired
        self.desired = target
        try:
            self.command(now)
        except FeedbackUnavailable:
            self.desired = previous
            raise

    def command(self, now):
        correction = self.checked_feedback(now)
        if self.desired is None:
            raise FeedbackUnavailable("no_position_reference")
        # The FCU position loop sees (p_cmd - p_raw). With this compensation it
        # sees (p_reference - p_eskf), without changing its internal PID gains.
        target = self.desired+correction
        if (not .7 <= target[2] <= 1.3
                or np.linalg.norm((target-self.raw_origin)[:2]) > 8.5):
            raise FeedbackUnavailable("compensated_target_outside_bridge_bounds")
        return target
