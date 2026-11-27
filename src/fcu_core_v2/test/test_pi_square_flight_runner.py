#!/usr/bin/env python3
"""Exercise the whole square runner against fake ROS services and telemetry."""

import math
import os
import signal
import subprocess
import sys
import threading
import time
import xmlrpc.client

import rospy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, NavSatFix
from std_msgs.msg import UInt8, UInt32
from std_srvs.srv import Trigger, TriggerResponse

sys.path.insert(0, '/opt/ros_ws_gnss/src/fcu_core_v2/scripts')
from pi_square_flight import FlightAbort, Telemetry, execute  # noqa: E402


def main():
    address = 'http://127.0.0.1:11325'
    os.environ['ROS_MASTER_URI'] = address
    master_process = subprocess.Popen(
        ['roscore', '-p', '11325'], stdout=subprocess.DEVNULL,
        stderr=subprocess.STDOUT, start_new_session=True)
    try:
        master = xmlrpc.client.ServerProxy(address)
        deadline = time.monotonic()+10
        while time.monotonic() < deadline:
            try:
                if master.getPid('/square_runner_test')[0] == 1:
                    break
            except OSError:
                pass
            time.sleep(.1)
        else:
            raise AssertionError('test ROS master did not start')
        rospy.init_node('square_runner_test', disable_signals=True)
        rospy.set_param('/fcu_bridge_001/square_control_enabled', True)
        odom_pub = rospy.Publisher('/odom_global_eskf', Odometry, queue_size=10)
        gnss_pub = rospy.Publisher('/gnss_global_001', NavSatFix, queue_size=10)
        battery_pub = rospy.Publisher('/battery_state', BatteryState, queue_size=10)
        base_mode_pub = rospy.Publisher('/fcu_bridge_001/fcu_base_mode', UInt8,
                                        queue_size=10)
        custom_mode_pub = rospy.Publisher('/fcu_bridge_001/fcu_custom_mode', UInt32,
                                          queue_size=10)
        system_status_pub = rospy.Publisher('/fcu_bridge_001/fcu_system_status',
                                            UInt8, queue_size=10)
        state = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'target': (0.0, 0.0, 1.0),
                 'takeoff': False, 'interlock': True, 'armed': False,
                 'arm_count': 0, 'land_count': 0, 'no_motor_arm': False,
                 'auto_mode': True}
        lock = threading.Lock()
        stop = threading.Event()

        def on_target(message):
            with lock:
                if abs(message.point.x)+abs(message.point.y) > .01:
                    assert time.monotonic()-state['takeoff_requested_at'] >= 6., 'horizontal target before FC climb finished'
                state['target'] = (message.point.x, message.point.y,
                                   message.point.z)

        rospy.Subscriber('/eskf_control/target', PointStamped,
                         on_target, queue_size=10)

        def arm_handler(_request):
            with lock:
                state['arm_count'] += 1
                state['interlock'] = True
            return TriggerResponse(success=True, message='fake arm')

        def takeoff_handler(_request):
            state['takeoff_requested_at'] = time.monotonic()
            arm_handler(_request)  # The configured ESKF takeoff service arms once.
            with lock:
                state['takeoff'] = True
                if not state['no_motor_arm']:
                    state['armed'] = True
            return TriggerResponse(success=True, message='fake takeoff')

        def land_handler(_request):
            with lock:
                state['land_count'] += 1
            return TriggerResponse(success=True, message='fake land')

        def disarm_handler(_request):
            with lock:
                state['interlock'] = False
                state['armed'] = False
            return TriggerResponse(success=True, message='fake disarm')

        services = [
            rospy.Service('/eskf_control/arm', Trigger, arm_handler),
            rospy.Service('/eskf_control/takeoff', Trigger, takeoff_handler),
            rospy.Service('/eskf_control/land', Trigger, land_handler),
            rospy.Service('/eskf_control/disarm', Trigger, disarm_handler),
        ]
        assert len(services) == 4

        def publish_fake_telemetry():
            previous = time.monotonic()
            while not stop.is_set() and not rospy.is_shutdown():
                now = time.monotonic()
                dt = max(0.0, min(now-previous, .1))
                previous = now
                with lock:
                    if state['takeoff'] and state['armed']:
                        tx, ty, _ = state['target']
                        dx, dy = tx-state['x'], ty-state['y']
                        distance = math.hypot(dx, dy)
                        step = min(distance, 2.5*dt)
                        if distance:
                            state['x'] += dx/distance*step
                            state['y'] += dy/distance*step
                        state['z'] = min(1.0, state['z']+1.0*dt)
                    x, y, z = state['x'], state['y'], state['z']
                    base_mode = (8 | int(state['interlock']) |
                                 (128 if state['armed'] else 0))
                    climb_finished = (state['takeoff'] and
                                      now-state['takeoff_requested_at'] >= 6.)
                    system_status = (32 if state['auto_mode'] and climb_finished else 16) if z >= .8 else 0
                odom = Odometry()
                odom.header.stamp = rospy.Time.now()
                odom.pose.pose.position.x = x
                odom.pose.pose.position.y = y
                odom.pose.pose.position.z = z
                odom_pub.publish(odom)
                gnss = NavSatFix()
                gnss.header.stamp = odom.header.stamp
                gnss.status.service = 8206
                gnss_pub.publish(gnss)
                battery = BatteryState()
                battery.header.stamp = odom.header.stamp
                battery.voltage = 7.5
                battery_pub.publish(battery)
                base_mode_pub.publish(UInt8(data=base_mode))
                custom_mode_pub.publish(UInt32(data=3))
                system_status_pub.publish(UInt8(data=system_status))
                stop.wait(.05)

        thread = threading.Thread(target=publish_fake_telemetry, daemon=True)
        thread.start()
        try:
            telemetry = Telemetry()
            started = time.monotonic()
            execute(telemetry, 5.1)
            assert state['takeoff_requested_at']-started < 2., 'redundant preflight dwell'
            with lock:
                assert state['arm_count'] == 1, state
                assert state['land_count'] == 1, state
                assert state['armed'] and state['interlock'], state
                assert math.hypot(state['x'], state['y']) < .5, state
                state.update(x=0.0, y=0.0, z=0.0, takeoff=False,
                             interlock=False, armed=False, arm_count=0,
                             land_count=0, no_motor_arm=True)
            deadline = time.monotonic()+2.0
            while time.monotonic() < deadline:
                current_pose = telemetry.snapshot()[0]
                if current_pose is not None and current_pose[3] == 0.0:
                    break
                time.sleep(.05)
            else:
                raise AssertionError('fake telemetry did not reset to ground')
            try:
                execute(telemetry, 5.1)
            except FlightAbort as error:
                assert 'motors did not arm' in str(error), error
            else:
                raise AssertionError('runner ignored failed motor arming')
            with lock:
                assert state['arm_count'] == 1 and state['land_count'] == 1
                assert not state['armed'] and not state['interlock'], state
                assert state['z'] == 0.0, state
                state.update(takeoff=False, no_motor_arm=False,
                             auto_mode=False, arm_count=0, land_count=0)
            deadline = time.monotonic()+2.0
            while time.monotonic() < deadline:
                base_mode = telemetry.flight_state()[0]
                if base_mode is not None and not base_mode[1] & 0x81:
                    break
                time.sleep(.05)
            else:
                raise AssertionError('fake telemetry did not report locked motors')
            try:
                execute(telemetry, 5.1)
            except FlightAbort as error:
                assert 'did not enter autonomous flight' in str(error), error
            else:
                raise AssertionError('runner accepted non-autonomous flight')
            with lock:
                assert state['land_count'] == 1, state
            print('PASS: whole square runner armed, climbed, visited four '
                  'fake corners, returned, requested landing; no-motor-arm '
                  'and non-autonomous modes aborted with landing')
        finally:
            stop.set()
            thread.join(timeout=2)
            rospy.signal_shutdown('test complete')
    finally:
        os.killpg(master_process.pid, signal.SIGINT)
        try:
            master_process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(master_process.pid, signal.SIGTERM)
            master_process.wait(timeout=5)


if __name__ == '__main__':
    main()
