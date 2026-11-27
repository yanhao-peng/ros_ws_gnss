#!/usr/bin/env python3
"""Operator-started 5 m square using ESKF position feedback; never autostarts.

Requires the opt-in fcu_pi_uart_square.launch profile and an on-site pilot.
The bridge independently rejects out-of-bounds/stale targets and lands if the
stream stops. A queued MAVLink command is not proof that the aircraft obeyed it.
"""

import argparse
import json
import math
from pathlib import Path
import statistics
import sys
import threading
import time

import rospy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, NavSatFix
from std_msgs.msg import String, UInt8, UInt32
from std_srvs.srv import Trigger

# catkin's generated executable directory also contains a pi_square_plan.py
# relay. Put the source directory first so this imports the actual module.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from pi_square_plan import RouteAbort, SquareRouteTracker, square_waypoints


class FlightAbort(RuntimeError):
    pass


class ControllerLanding(FlightAbort):
    """The controller already owns landing; the route must stop without resending."""
    pass


class Telemetry:
    def __init__(self, odom_topic='/odom_global_eskf'):
        self.lock = threading.Lock()
        self.pose = None
        self.control = None
        rospy.Subscriber("/eskf_control/status", String, self.on_control_status, queue_size=10)
        self.gnss = None
        self.voltage = None
        self.base_mode = None
        self.custom_mode = None
        self.system_status = None
        rospy.Subscriber(odom_topic, Odometry, self.on_pose, queue_size=10)
        rospy.Subscriber('/gnss_global_001', NavSatFix, self.on_gnss, queue_size=10)
        rospy.Subscriber('/battery_state', BatteryState, self.on_battery, queue_size=10)
        rospy.Subscriber('/fcu_bridge_001/fcu_base_mode', UInt8,
                         self.on_base_mode, queue_size=10)
        rospy.Subscriber('/fcu_bridge_001/fcu_custom_mode', UInt32,
                         self.on_custom_mode, queue_size=10)
        rospy.Subscriber('/fcu_bridge_001/fcu_system_status', UInt8,
                         self.on_system_status, queue_size=10)

    def on_control_status(self, message):
        try:
            value = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.control = (time.monotonic(), value)

    def control_state(self):
        with self.lock:
            return self.control

    def on_pose(self, message):
        p = message.pose.pose.position
        with self.lock:
            self.pose = (time.monotonic(), p.x, p.y, p.z)

    def on_gnss(self, message):
        with self.lock:
            self.gnss = (time.monotonic(), message.status.service)

    def on_battery(self, message):
        with self.lock:
            self.voltage = (time.monotonic(), message.voltage)

    def on_base_mode(self, message):
        with self.lock:
            self.base_mode = (time.monotonic(), message.data)

    def on_custom_mode(self, message):
        with self.lock:
            self.custom_mode = (time.monotonic(), message.data)

    def on_system_status(self, message):
        with self.lock:
            self.system_status = (time.monotonic(), message.data)

    def snapshot(self):
        with self.lock:
            return self.pose, self.gnss, self.voltage

    def flight_state(self):
        with self.lock:
            return self.base_mode, self.custom_mode, self.system_status


def checked_control_state(telemetry, preflight=False, allow_starting=False):
    state = telemetry.control_state()
    if state is None or time.monotonic()-state[0] > 1.5:
        raise FlightAbort('experiment controller status missing or stale')
    value = state[1]
    stage = value.get('stage')
    if stage == 'landing':
        reason = value.get('last_land_reason') or value.get('reason')
        raise ControllerLanding('controller already requested landing: '+str(reason))
    if preflight:
        if stage not in ('idle', 'landed') or not value.get('ready') or not value.get('allow_flight_commands'):
            raise FlightAbort('experiment controller not ready for takeoff')
    elif stage not in (('active', 'starting') if allow_starting else ('active',)):
        raise FlightAbort('experiment controller left active flight: '+str(stage))
    return value


def checked_flight_state(telemetry):
    base_mode, custom_mode, system_status = telemetry.flight_state()
    now = time.monotonic()
    if (base_mode is None or custom_mode is None or system_status is None or
            any(now-item[0] > 2.0 for item in
                (base_mode, custom_mode, system_status))):
        raise FlightAbort('flight-controller heartbeat state is missing or stale')
    return base_mode[1], custom_mode[1], system_status[1]


def checked_pose(telemetry, origin=None, min_voltage=5.1, containment_radius=8.0):
    pose, gnss, battery = telemetry.snapshot()
    now = time.monotonic()
    if pose is None or now - pose[0] > 0.5:
        raise FlightAbort('flight-controller position is missing or stale')
    if gnss is None or now - gnss[0] > 2.0 or not gnss[1]:
        raise FlightAbort('GNSS telemetry is missing or invalid')
    if battery is None or now - battery[0] > 2.0:
        raise FlightAbort('battery telemetry is missing or stale')
    if not math.isfinite(battery[1]) or battery[1] <= min_voltage:
        raise FlightAbort('flight-controller voltage below configured floor')
    if not all(math.isfinite(value) for value in pose[1:]):
        raise FlightAbort('non-finite flight-controller position')
    if origin is not None:
        x0, y0, z0 = origin
        if math.hypot(pose[1]-x0, pose[2]-y0) > containment_radius:
            raise FlightAbort('aircraft outside square containment radius')
        if pose[3]-z0 > 1.5 or pose[3]-z0 < -0.4:
            raise FlightAbort('aircraft outside height containment band')
    return pose[1:]


def publish_target(publisher, waypoint):
    target = PointStamped()
    target.header.stamp = rospy.Time.now()
    target.header.frame_id = 'map'
    target.point.x, target.point.y, target.point.z = waypoint
    publisher.publish(target)


def wait_still(telemetry, min_voltage):
    # ROS subscriber connections are asynchronous. Wait for the first complete
    # live set before starting the five-second stationary baseline.
    ready_deadline = time.monotonic()+8.0
    while not rospy.is_shutdown():
        pose, gnss, battery = telemetry.snapshot()
        now = time.monotonic()
        if (pose is not None and gnss is not None and battery is not None and
                now-pose[0] <= 0.5 and now-gnss[0] <= 2.0 and
                now-battery[0] <= 2.0):
            break
        if now >= ready_deadline:
            raise FlightAbort('preflight telemetry did not become ready')
        time.sleep(0.1)
    samples = []
    deadline = time.monotonic()+5.0
    while time.monotonic() < deadline and not rospy.is_shutdown():
        samples.append(checked_pose(telemetry, min_voltage=min_voltage))
        time.sleep(0.1)
    if len(samples) < 30:
        raise FlightAbort('not enough stationary position samples')
    x = statistics.median(sample[0] for sample in samples)
    y = statistics.median(sample[1] for sample in samples)
    z = statistics.median(sample[2] for sample in samples)
    if max(math.hypot(px-x, py-y) for px, py, _ in samples) > 1.0:
        raise FlightAbort('ground position noise or motion exceeded 1 m')
    if max(abs(pz-z) for _, _, pz in samples) > 0.3:
        raise FlightAbort('ground height was unstable')
    return x, y, z


def wait_ready_pose(telemetry, min_voltage):
    # Calibration and stationary validation run in the waiting controller.
    # Only await fresh subscriber data here; do not add another ground dwell.
    deadline = time.monotonic()+2.
    while not rospy.is_shutdown():
        try:
            checked_flight_state(telemetry)
            return checked_pose(telemetry, min_voltage=min_voltage)
        except FlightAbort:
            if time.monotonic() >= deadline:
                raise
            time.sleep(.02)
    raise FlightAbort('ROS shut down while receiving telemetry')


def require_service(service, label):
    result = service()
    if not result.success:
        raise FlightAbort('{} refused: {}'.format(label, result.message))
    rospy.logwarn('%s queued: %s', label, result.message)


def execute(telemetry, min_voltage, side_m=5.0, control_prefix='/eskf_control',
            target_topic='/eskf_control/target', arrival_radius=.5):
    if not rospy.get_param('/fcu_bridge_001/square_control_enabled', False):
        raise FlightAbort('the opt-in square bridge is not active')
    for name in ('arm', 'takeoff', 'land', 'disarm'):
        rospy.wait_for_service(control_prefix+'/'+name, timeout=8.0)
    arm = rospy.ServiceProxy(control_prefix+'/arm', Trigger)
    takeoff = rospy.ServiceProxy(control_prefix+'/takeoff', Trigger)
    land = rospy.ServiceProxy(control_prefix+'/land', Trigger)
    disarm = rospy.ServiceProxy(control_prefix+'/disarm', Trigger)
    publisher = rospy.Publisher(target_topic, PointStamped,
                                queue_size=1)
    origin = (wait_ready_pose(telemetry, min_voltage) if control_prefix == '/eskf_control'
              else wait_still(telemetry, min_voltage))
    base_mode, custom_mode, system_status = checked_flight_state(telemetry)
    if control_prefix == "/eskf_control":
        checked_control_state(telemetry, preflight=True)
    if base_mode & 0x80:
        raise FlightAbort('FCU must begin motor-disarmed')
    if base_mode & 0x01:
        rospy.logwarn('Hardware interlock already open; controller will verify ESC initialization before takeoff')
    if custom_mode != 3:
        raise FlightAbort('FCU is not in vendor autonomous-navigation mode')
    # Firmware reports MODE_AUTO only after entering AltHold_Flying. On the
    # ground it retains MODE_ATTITUDE/POSITION, even with CH7 set to auto.
    waypoints = square_waypoints(side_m=side_m, altitude_m=origin[2]+1.0,
                                 origin_x_m=origin[0], origin_y_m=origin[1])
    tracker = SquareRouteTracker(waypoints, arrival_radius_m=arrival_radius,
                                 dwell_s=2.0, leg_timeout_s=25.0,
                                 altitude_tolerance_m=0.5,
                                 boundary_margin_m=1.0)
    rospy.logwarn('Square origin %.2f, %.2f; %.1f m side; 1 m target height',
                  origin[0], origin[1], side_m)
    flight_requested = False
    arm_requested = False
    controller_landing = False
    try:
        if control_prefix != '/eskf_control':
            arm_requested = True
            require_service(arm, 'arm')
            arm_deadline = time.monotonic()+4.0
            while time.monotonic() < arm_deadline:
                base_mode, _, _ = checked_flight_state(telemetry)
                if base_mode & 0x01:
                    break
                time.sleep(0.1)
            else:
                raise FlightAbort('FCU did not report interlock opened after arm')
        flight_requested = True
        require_service(takeoff, 'takeoff')
        hold = waypoints[0]
        climb_started = time.monotonic()
        at_height_since = None
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            x, y, z = checked_pose(telemetry, origin, min_voltage, math.sqrt(2.)*side_m+1.)
            if control_prefix == "/eskf_control":
                checked_control_state(telemetry, allow_starting=True)
            publish_target(publisher, hold)
            now = time.monotonic()
            base_mode, custom_mode, system_status = checked_flight_state(telemetry)
            if now-climb_started > 5.0 and not base_mode & 0x80:
                raise FlightAbort('FCU interlock opened but motors did not arm')
            if base_mode & 0x80 and z-origin[2] >= 0.8:
                if at_height_since is None:
                    at_height_since = now
                if (now-at_height_since >= 2.0 and custom_mode == 3
                        and system_status >> 4 == 2):
                    break
            else:
                at_height_since = None
            if now-climb_started > 15.0:
                if at_height_since is not None and now-at_height_since >= 2.0:
                    raise FlightAbort('FCU did not enter autonomous flight after takeoff')
                raise FlightAbort('1 m takeoff height was not reached')
            rate.sleep()
        if rospy.is_shutdown():
            raise FlightAbort('ROS shut down during climb')
        base_mode, custom_mode, system_status = checked_flight_state(telemetry)
        if not base_mode & 0x80 or custom_mode != 3 or system_status >> 4 != 2:
            raise FlightAbort('FCU did not enter autonomous flight after takeoff')
        rospy.logwarn('Takeoff height observed; beginning %.1f m square', side_m)
        while not rospy.is_shutdown():
            x, y, z = checked_pose(telemetry, origin, min_voltage, math.sqrt(2.)*side_m+1.)
            if control_prefix == "/eskf_control":
                checked_control_state(telemetry)
            base_mode, custom_mode, system_status = checked_flight_state(telemetry)
            if not base_mode & 0x80 or custom_mode != 3 or system_status >> 4 != 2:
                raise FlightAbort('FCU left autonomous flight during square route')
            try:
                progress = tracker.observe(time.monotonic(), x, y, z)
            except RouteAbort as error:
                raise FlightAbort(str(error))
            if progress['stage'] == 'complete':
                rospy.logwarn('Four legs observed complete; requesting landing')
                return
            publish_target(publisher, waypoints[progress['next_index']])
            rate.sleep()
        raise FlightAbort('ROS shut down during route')
    except ControllerLanding:
        controller_landing = True
        rospy.logerr('Protective landing already requested; square route stopped. '
                     'Pilot must observe descent and take over immediately if it does not descend.')
        raise
    finally:
        if flight_requested:
            if control_prefix == '/eskf_control':
                observed = telemetry.control_state()
                if observed is not None and time.monotonic()-observed[0] <= 1.5:
                    controller_landing = controller_landing or observed[1].get('stage') == 'landing'
            try:
                if controller_landing:
                    rospy.logwarn('Route does not resend the controller landing request')
                else:
                    result = land()
                    rospy.logwarn('Landing request after route/abort: %s', result.message)
            except Exception as error:
                rospy.logerr('Could not queue landing; pilot must take over: %s', error)
            # This FCU ignores NAV_LAND while it is still in MotorStopped.
            # Only re-lock when fresh heartbeat data proves motors are not armed;
            # never send a disarm request when it might be airborne.
            try:
                base_mode, _, _ = checked_flight_state(telemetry)
                if not base_mode & 0x80:
                    result = disarm()
                    rospy.logwarn('Motor-disarmed abort; FCU lock request: %s',
                                  result.message)
            except Exception as error:
                rospy.logerr('Could not verify motor state or lock FCU; '
                             'pilot must verify lock: %s', error)
        elif arm_requested:
            try:
                result = disarm()
                rospy.logwarn('Disarm request after pre-takeoff abort: %s', result.message)
            except Exception as error:
                rospy.logerr('Could not queue disarm; pilot must lock FCU: %s', error)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true',
                        help='actually send arm, takeoff, target, and land commands')
    parser.add_argument('--min-voltage', type=float, default=5.1,
                        help='operator-configured landing voltage; default 5.1 V')
    parser.add_argument('--side-m', type=float, default=5.0)
    parser.add_argument('--arrival-radius', type=float, default=.5)
    parser.add_argument('--odom-topic', default='/odom_global_eskf')
    parser.add_argument('--control-prefix', default='/eskf_control')
    parser.add_argument('--target-topic', default='/eskf_control/target')
    args = parser.parse_args()
    if not args.execute:
        parser.error('no flight on default invocation; use --execute after preflight')
    if not math.isfinite(args.min_voltage) or args.min_voltage < 5.1:
        parser.error('minimum voltage must be at least 5.1 V')
    if not math.isfinite(args.side_m) or not 0. < args.side_m <= 5.0:
        parser.error('side-m must be positive and no more than 5 m for this profile')
    if not math.isfinite(args.arrival_radius) or not 0. < args.arrival_radius < args.side_m/2.:
        parser.error('arrival-radius must be positive and smaller than half a leg')
    rospy.init_node('pi_square_flight', disable_signals=False)
    try:
        execute(Telemetry(args.odom_topic), args.min_voltage, args.side_m,
                args.control_prefix, args.target_topic, args.arrival_radius)
    except (FlightAbort, OSError, rospy.ROSException, rospy.ServiceException) as error:
        print('Square flight aborted: {}'.format(error), file=sys.stderr, flush=True)
        rospy.logerr('Square flight aborted: %s', error)
        raise SystemExit(1)


if __name__ == '__main__':
    main()
