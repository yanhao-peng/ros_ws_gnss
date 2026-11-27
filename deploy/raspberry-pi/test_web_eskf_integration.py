#!/usr/bin/env python3
"""Test real backend modules with mocked control calls; never initializes ROS."""

import argparse
import asyncio
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


class WebEskfIntegrationTest(unittest.TestCase):
    def setUp(self):
        self.original = {name: getattr(settings, name) for name in (
            'ROS_ODOM_TWIST_BODY', 'ROS_CONTROL_PREFIX', 'ONE_CLICK_TAKEOFF',
            'ROS_VOLTAGE_POLICY', 'LANDING_VOLTAGE', 'DEFAULT_TAKEOFF_ALT')}
        settings.ROS_ODOM_TWIST_BODY = True
        settings.ROS_CONTROL_PREFIX = '/eskf_control'
        settings.ONE_CLICK_TAKEOFF = True
        settings.ROS_VOLTAGE_POLICY = True
        settings.LANDING_VOLTAGE = 5.1
        settings.DEFAULT_TAKEOFF_ALT = 1.

    def tearDown(self):
        for key, value in self.original.items():
            setattr(settings, key, value)

    def test_fused_body_velocity_is_rotated_and_raw_imu_cannot_overwrite_attitude(self):
        fcu = RosFlightController()
        msg = Odometry()
        msg.pose.pose.orientation.z = math.sqrt(.5)
        msg.pose.pose.orientation.w = math.sqrt(.5)
        msg.twist.twist.linear.x = 1.
        fcu._on_odom(msg)
        self.assertAlmostEqual(fcu.vx, 0.)
        self.assertAlmostEqual(fcu.vy, 1.)
        self.assertAlmostEqual(fcu.yaw, 90.)
        fcu._on_imu(Imu())
        self.assertAlmostEqual(fcu.yaw, 90.)

    def test_arm_and_takeoff_use_eskf_without_raw_fallback(self):
        fcu = RosFlightController()
        fcu._call_trigger_service = Mock(return_value=(True, 'mock queued', 0))
        self.assertTrue(fcu.arm()[0])
        self.assertTrue(fcu.takeoff(1.)[0])
        self.assertEqual(fcu._call_trigger_service.call_args_list[0].args[0], ['/eskf_control/arm'])
        self.assertEqual(fcu._call_trigger_service.call_args_list[1].args[0], ['/eskf_control/takeoff'])
        self.assertTrue(fcu.arm_requested)
        self.assertFalse(fcu.armed)
        self.assertEqual(fcu._control_services('land')[0], '/eskf_control/land')

    def test_voltage_policy_does_not_trigger_old_percentage_floor(self):
        fcu = RosFlightController()
        fcu.voltage, fcu.battery_pct = 6., 0.
        self.assertFalse(fcu.get_telemetry_snapshot()['battery']['critical_rtl'])
        fcu.voltage = 5.1
        self.assertTrue(fcu.get_telemetry_snapshot()['battery']['critical_rtl'])

    def snapshot(self, voltage=6., satellites=12):
        return dict(data_source='ros',
                    state=dict(heartbeat_age_sec=.01, link_healthy=True, home_lat=30.,
                               home_lon=120., in_air=False),
                    battery=dict(percentage=0., voltage=voltage),
                    gps=dict(fix_type=2, satellites_visible=satellites, fix_desc='vendor fix 2'))

    def preflight(self, **kwargs):
        with patch.object(watchdog_module, 'get_fcu', return_value=SimpleNamespace(
                get_telemetry_snapshot=lambda: self.snapshot(**kwargs))):
            return watchdog_module.SafetyWatchdog.run_preflight_check(1., True)

    def test_preflight_uses_5_1_voltage_and_real_gnss_satellite_count(self):
        self.assertTrue(self.preflight(voltage=5.101).all_passed)
        self.assertFalse(self.preflight(voltage=5.1).all_passed)
        self.assertFalse(self.preflight(voltage=float('nan')).all_passed)
        self.assertFalse(self.preflight(satellites=0).all_passed)
        with patch.object(watchdog_module, 'get_fcu', return_value=SimpleNamespace(
                get_telemetry_snapshot=self.snapshot)):
            self.assertFalse(watchdog_module.SafetyWatchdog.run_preflight_check(5., True).all_passed)

    def test_vendor_fix_is_preserved_and_home_is_set_only_from_valid_coordinates(self):
        fcu = RosFlightController()
        msg = NavSatFix()
        msg.latitude, msg.longitude = 30., 120.
        msg.status.service = (2 << 12) | 12
        fcu._on_gnss(msg)
        self.assertEqual(fcu.fix_type, 2)
        self.assertEqual(fcu.satellites, 12)
        self.assertEqual(fcu.home_lat, 30.)

    def test_one_click_api_forwards_one_takeoff_request_without_extra_confirmation(self):
        fake = Mock()
        fake.get_telemetry_snapshot.return_value = dict(data_source='ros')
        fake.takeoff.return_value = (True, 'mock queued', 0)
        req = CommandRequest(command_id='eskf-mocked-test', action='takeoff', params={})
        control_module._executed_commands.clear()
        with patch.object(control_module, 'get_fcu', return_value=fake), patch.object(
                control_module.safety_watchdog, 'run_preflight_check',
                return_value=SimpleNamespace(all_passed=True)) as preflight:
            result = asyncio.run(control_module.takeoff(req))
        self.assertTrue(result.success)
        self.assertTrue(preflight.call_args.kwargs['operator_confirmed_ground'])
        fake.takeoff.assert_called_once_with(altitude=1.)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend', required=True)
    args, unittest_args = parser.parse_known_args()
    sys.path.insert(0, str(Path(args.backend).resolve()))
    from app.core.config import settings
    from app.fcu.ros_controller import RosFlightController
    from app.schemas.control import CommandRequest
    from app.services import safety_watchdog as watchdog_module
    from app.api.v1 import control as control_module
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, NavSatFix
    unittest.main(argv=[sys.argv[0]]+unittest_args)
