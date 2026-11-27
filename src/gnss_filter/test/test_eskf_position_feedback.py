#!/usr/bin/env python3
import sys
from pathlib import Path
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from gnss_filter.feedback_control import EskfPositionFeedback, FeedbackUnavailable


def feed(controller, now=1., raw=(.2, -.1, .08), fused=(0., 0., 0.), voltage=7.5):
    controller.set_position("raw", now, raw)
    controller.set_position("fused", now, fused, [.0009]*3)
    controller.battery = (now, voltage)
    controller.gnss = (now, 2, 12)
    controller.estimator = (now, dict(model="inertial_eskf_15", mode="running", numerical_faults=0))


class PositionFeedbackTest(unittest.TestCase):
    def test_vendor_stationary_flag_is_only_required_before_takeoff(self):
        controller = EskfPositionFeedback()
        feed(controller)
        controller.gnss = (1., 1, 12)
        with self.assertRaisesRegex(FeedbackUnavailable, 'gnss_fix_not_ready'):
            controller.prepare_takeoff(1.)
        feed(controller)
        controller.prepare_takeoff(1.)
        controller.stage = 'active'
        controller.gnss = (1., 1, 12)
        controller.command(1.)
        for fix, satellites in [(0, 12), (1, 9)]:
            controller.gnss = (1., fix, satellites)
            with self.assertRaisesRegex(FeedbackUnavailable, 'gnss_fix_not_ready'):
                controller.command(1.)

    def test_readiness_does_not_activate_flight(self):
        controller = EskfPositionFeedback()
        feed(controller)
        controller.prepare_takeoff(1.)
        self.assertEqual(controller.stage, "idle")
        np.testing.assert_allclose(controller.command(1.), [.2, -.1, 1.08])

    def test_fcu_position_error_equals_eskf_position_error(self):
        controller = EskfPositionFeedback()
        feed(controller)
        controller.prepare_takeoff(1.)
        controller.stage = "active"
        controller.set_target(1., [1., 2., 1.])
        np.testing.assert_allclose(controller.command(1.)-controller.raw[1],
                                   controller.desired-controller.fused[1])

    def test_landing_threshold_is_5_1_volts_including_equality(self):
        for voltage in [5.1, 5.099, float("nan")]:
            controller = EskfPositionFeedback()
            feed(controller, voltage=voltage)
            with self.assertRaises(FeedbackUnavailable):
                controller.prepare_takeoff(1.)
        for voltage in [5.101, 6.0, 7.5]:
            controller = EskfPositionFeedback()
            feed(controller, voltage=voltage)
            controller.prepare_takeoff(1.)

    def test_stale_and_disagreeing_feedback_is_rejected(self):
        controller = EskfPositionFeedback()
        feed(controller)
        with self.assertRaisesRegex(FeedbackUnavailable, "eskf_position"):
            controller.prepare_takeoff(1.2)
        feed(controller, raw=(1., 0., 0.))
        with self.assertRaisesRegex(FeedbackUnavailable, "disagreement"):
            controller.prepare_takeoff(1.)

    def test_estimator_fault_and_uncertainty_are_rejected(self):
        controller = EskfPositionFeedback()
        feed(controller)
        controller.estimator[1]["numerical_faults"] = 1
        with self.assertRaisesRegex(FeedbackUnavailable, "not_running"):
            controller.prepare_takeoff(1.)
        feed(controller)
        controller.set_position("fused", 1., [0., 0., 0.], [1., 1., 1.])
        with self.assertRaisesRegex(FeedbackUnavailable, "uncertain"):
            controller.prepare_takeoff(1.)

    def test_invalid_target_does_not_replace_previous_reference(self):
        controller = EskfPositionFeedback()
        feed(controller)
        controller.prepare_takeoff(1.)
        controller.stage = "active"
        original = controller.desired.copy()
        with self.assertRaises(FeedbackUnavailable):
            controller.set_target(1., [10., 0., 1.])
        np.testing.assert_array_equal(controller.desired, original)

    def test_all_five_meter_corners_accept_feedback_compensation(self):
        controller = EskfPositionFeedback()
        feed(controller)
        controller.prepare_takeoff(1.)
        controller.stage = "active"
        for x, y in [(0., 0.), (5., 0.), (5., 5.), (0., 5.), (0., 0.)]:
            controller.set_target(1., [x, y, 1.])
            np.testing.assert_allclose(controller.command(1.), [x+.2, y-.1, 1.08])

    def test_closed_loop_uses_fused_position_instead_of_raw_bias(self):
        # Mathematical interface test: assume fused position equals truth and
        # raw FCU position has a known bias. This is not an accuracy claim about
        # the real GNSS, whose common bias the ESKF cannot observe independently.
        controller = EskfPositionFeedback()
        bias = np.array([.2, -.1, .08])
        feed(controller, raw=bias)
        controller.prepare_takeoff(1.)
        controller.stage = "active"
        target = np.array([1., 0., 1.])
        controller.set_target(1., target)
        fused_truth = np.zeros(3)
        baseline_truth = np.zeros(3)
        for index in range(300):
            now = 1.+index*.05
            feed(controller, now, fused_truth+bias, fused_truth)
            fused_truth += .05*(controller.command(now)-(fused_truth+bias))
            baseline_truth += .05*(target-(baseline_truth+bias))
        self.assertLess(np.linalg.norm(fused_truth-target), .001)
        self.assertGreater(np.linalg.norm(baseline_truth-target), .2)


if __name__ == "__main__":
    unittest.main()
