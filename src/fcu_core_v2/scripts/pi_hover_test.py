#!/usr/bin/env python3
"""One-shot, operator-supervised Pi takeoff/hover/land test.

The FCU's takeoff altitude is firmware-defined. This program monitors the
reported relative rise and sends land after the requested hover interval.
"""

import argparse
import json
import math
import os
import signal
import sys
import threading
import time

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Telemetry:
    def __init__(self):
        self.lock = threading.Lock()
        self.odom = None
        self.battery = None
        self.gnss = None
        self.ekf = None

    def on_odom(self, message):
        position = message.pose.pose.position
        with self.lock:
            self.odom = (time.monotonic(), position.x, position.y, position.z)

    def on_battery(self, message):
        with self.lock:
            self.battery = (time.monotonic(), message.voltage)

    def on_gnss(self, message):
        with self.lock:
            self.gnss = (time.monotonic(), message.latitude, message.longitude,
                         message.status.service & 0xff,
                         message.status.service >> 12)

    def on_ekf(self, message):
        try:
            value = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.ekf = (time.monotonic(), value)

    def snapshot(self):
        with self.lock:
            return self.odom, self.battery, self.gnss, self.ekf


def save_status(path, stage, **details):
    value = dict(stage=stage, time=time.time(), **details)
    temporary = path + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as stream:
        json.dump(value, stream, ensure_ascii=False, sort_keys=True)
    os.replace(temporary, path)
    print(json.dumps(value, ensure_ascii=False, sort_keys=True), flush=True)


def checked_snapshot(telemetry, minimum_voltage):
    odom, battery, gnss, ekf = telemetry.snapshot()
    now = time.monotonic()
    if odom is None or battery is None or gnss is None or ekf is None:
        raise RuntimeError('missing odometry, battery, GNSS, or EKF telemetry')
    if (now - odom[0] > 1.0 or now - battery[0] > 2.0 or
            now - gnss[0] > 1.0 or now - ekf[0] > 2.0):
        raise RuntimeError('stale odometry, battery, GNSS, or EKF telemetry')
    if not all(math.isfinite(value) for value in odom[1:]):
        raise RuntimeError('nonfinite odometry')
    if not math.isfinite(battery[1]) or battery[1] < minimum_voltage:
        raise RuntimeError('battery voltage below configured test minimum')
    if (not math.isfinite(gnss[1]) or not math.isfinite(gnss[2]) or
            gnss[3] < 10 or gnss[4] < 2):
        raise RuntimeError('GNSS satellite count or fix state below test minimum')
    if ekf[1].get('mode') != 'running':
        raise RuntimeError('EKF is not running')
    return odom, battery, gnss, ekf


def call_service(name):
    rospy.wait_for_service(name, timeout=5)
    response = rospy.ServiceProxy(name, Trigger)()
    if not response.success:
        raise RuntimeError('{} rejected: {}'.format(name, response.message))
    return response.message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hover-seconds', type=float, default=10.0)
    parser.add_argument('--minimum-voltage', type=float, required=True)
    parser.add_argument('--liftoff-rise', type=float, default=0.6)
    parser.add_argument('--maximum-rise', type=float, default=2.0)
    parser.add_argument('--maximum-drift', type=float, default=1.5)
    parser.add_argument('--takeoff-timeout', type=float, default=15.0)
    parser.add_argument('--status-file', default='/tmp/pi_hover_test_status.json')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args(rospy.myargv()[1:])
    values = [args.hover_seconds, args.minimum_voltage, args.liftoff_rise,
              args.maximum_rise, args.maximum_drift, args.takeoff_timeout]
    if not all(math.isfinite(value) and value > 0 for value in values):
        parser.error('all numeric limits must be finite and positive')
    if args.liftoff_rise >= args.maximum_rise:
        parser.error('liftoff-rise must be below maximum-rise')

    rospy.init_node('pi_hover_test', disable_signals=True)
    stop_requested = [False]

    def stop_handler(signum, _frame):
        stop_requested[0] = True
        print('received signal {}; requesting land'.format(signum), flush=True)

    signal.signal(signal.SIGINT, stop_handler)
    signal.signal(signal.SIGTERM, stop_handler)
    telemetry = Telemetry()
    rospy.Subscriber('/odom_global_001', Odometry, telemetry.on_odom, queue_size=5)
    rospy.Subscriber('/battery_state', BatteryState, telemetry.on_battery, queue_size=5)
    rospy.Subscriber('/gnss_global_001', NavSatFix, telemetry.on_gnss, queue_size=5)
    rospy.Subscriber('/imu_position_ekf/status', String, telemetry.on_ekf, queue_size=5)

    save_status(args.status_file, 'waiting_for_telemetry')
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        try:
            baseline_odom, baseline_battery, baseline_gnss, baseline_ekf = checked_snapshot(
                telemetry, args.minimum_voltage)
            break
        except RuntimeError:
            time.sleep(.1)
    else:
        save_status(args.status_file, 'preflight_failed', reason='telemetry not ready')
        return 1

    baseline = baseline_odom[1:]
    start_resets = baseline_ekf[1].get('resets', 0)
    start_rejections = baseline_ekf[1].get('rejected_positions', 0)
    save_status(args.status_file, 'ready', voltage=baseline_battery[1],
                baseline_xyz=baseline, satellites=baseline_gnss[3],
                gnss_fix=baseline_gnss[4], dry_run=args.dry_run)
    if args.dry_run:
        return 0

    arm_sent = False
    takeoff_sent = False
    result = 1
    interruption_reason = None
    try:
        call_service('/fcu_bridge_001/arm')
        arm_sent = True
        save_status(args.status_file, 'arm_frame_queued')
        time.sleep(1.0)
        checked_snapshot(telemetry, args.minimum_voltage)
        if stop_requested[0]:
            raise RuntimeError('operator requested stop before takeoff')

        call_service('/fcu_bridge_001/takeoff')
        takeoff_sent = True
        start = time.monotonic()
        hover_start = None
        save_status(args.status_file, 'takeoff_frame_queued')
        while True:
            if stop_requested[0]:
                raise RuntimeError('operator requested stop')
            odom, battery, gnss, ekf = checked_snapshot(telemetry, args.minimum_voltage)
            rise = odom[3] - baseline[2]
            drift = math.hypot(odom[1] - baseline[0], odom[2] - baseline[1])
            if rise > args.maximum_rise or drift > args.maximum_drift:
                raise RuntimeError('altitude or horizontal drift exceeded test limit')
            if ekf[1].get('resets', 0) > start_resets or ekf[1].get(
                    'rejected_positions', 0) > start_rejections:
                raise RuntimeError('EKF reset or rejected position during flight')
            now = time.monotonic()
            if hover_start is None and rise >= args.liftoff_rise:
                hover_start = now
                save_status(args.status_file, 'hovering', rise_m=rise,
                            voltage=battery[1])
            if hover_start is not None and now - hover_start >= args.hover_seconds:
                result = 0
                break
            if hover_start is None and now - start >= args.takeoff_timeout:
                raise RuntimeError('no verified liftoff before timeout')
            time.sleep(.1)
    except (RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
        interruption_reason = str(error)
        save_status(args.status_file, 'flight_interrupted', reason=interruption_reason)
    finally:
        if takeoff_sent:
            try:
                call_service('/fcu_bridge_001/land')
                save_status(args.status_file, 'land_frame_queued',
                            hover_completed=(result == 0),
                            interruption_reason=interruption_reason)
            except (RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
                save_status(args.status_file, 'land_command_failed', reason=str(error))
                result = 1
        elif arm_sent:
            try:
                call_service('/fcu_bridge_001/disarm')
                save_status(args.status_file, 'disarm_frame_queued')
            except (RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
                save_status(args.status_file, 'disarm_command_failed', reason=str(error))
            result = 1
    return result


if __name__ == '__main__':
    sys.exit(main())
