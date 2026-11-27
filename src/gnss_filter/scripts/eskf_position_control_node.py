#!/usr/bin/env python3
"""One-click takeoff/hold using ESKF feedback; starts idle and sends no arm on boot."""

import json
import math
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, NavSatFix
from std_msgs.msg import String, UInt8
from std_srvs.srv import Trigger, TriggerResponse

from gnss_filter.feedback_control import EskfPositionFeedback, FeedbackUnavailable
from gnss_filter.experiment_recording import ExperimentRecording


# Hardware unlock enables the ESC power/signal path. Keep minimum output
# before requesting takeoff so the ESC can finish initialization. This adds
# startup margin; hardware response must still be verified by observation.
ESC_INITIALIZATION_SECONDS = 5.0


class EskfPositionControlNode:
    def __init__(self):
        self.lock = threading.RLock()
        self.command_lock = threading.Lock()
        self.feedback_mode = rospy.get_param('~feedback_mode', 'eskf')
        self.control_prefix = rospy.get_param('~control_prefix', '/eskf_control').rstrip('/')
        if not self.control_prefix.startswith('/') or not self.control_prefix:
            raise ValueError('control_prefix must be an absolute ROS namespace')
        self.allow_flight_commands = rospy.get_param('~allow_flight_commands', True)
        if not isinstance(self.allow_flight_commands, bool):
            raise ValueError('allow_flight_commands must be boolean')
        self.core = EskfPositionFeedback(
            landing_voltage=float(rospy.get_param("~landing_voltage", 5.1)),
            takeoff_height=float(rospy.get_param("~takeoff_height", 1.0)),
            feedback_mode=self.feedback_mode)
        defaults = {'fcu': ('/odom_global_001', None),
                    'legacy_kf': ('/odom_global_ekf', '/imu_position_ekf/status'),
                    'eskf': ('/odom_global_eskf', '/imu_position_eskf/status')}
        self.feedback_topic = rospy.get_param('~feedback_topic', defaults[self.feedback_mode][0])
        self.estimator_status_topic = rospy.get_param('~estimator_status_topic', defaults[self.feedback_mode][1])
        if self.feedback_mode == 'fcu' and self.feedback_topic != '/odom_global_001':
            raise ValueError('fcu feedback mode must use /odom_global_001')
        self.raw_prefix = "/fcu_bridge_001"
        self.base_mode = None
        self.last_land_attempt = 0.
        self.landing_pending = False
        self.last_command = None
        self.command_count = 0
        self.land_reason = None
        self.record_directory = rospy.get_param('~record_directory', '/experiments')
        self.recording = None
        self.last_record_directory = None
        self.recording_error = None
        self.landing_started_at = None
        self.command_topic = rospy.get_param('~command_topic', self.raw_prefix+'/square_target')
        if self.allow_flight_commands and (self.command_topic != self.raw_prefix+'/square_target'
                                          or self.control_prefix != '/eskf_control'):
            raise ValueError('live comparison must use the validated command topic and control prefix')
        self.publisher = rospy.Publisher(self.command_topic, PointStamped, queue_size=1)
        self.status_publisher = rospy.Publisher(self.control_prefix+"/status", String, queue_size=5, latch=True)
        self.subscribers = [
            rospy.Subscriber("/odom_global_001", Odometry, self.on_raw, queue_size=1, tcp_nodelay=True),
            rospy.Subscriber("/battery_state", BatteryState, self.on_battery, queue_size=1),
            rospy.Subscriber("/gnss_global_001", NavSatFix, self.on_gnss, queue_size=1),
            rospy.Subscriber(self.raw_prefix+"/fcu_base_mode", UInt8, self.on_mode, queue_size=1),
            rospy.Subscriber(self.control_prefix+"/target", PointStamped, self.on_target, queue_size=1),
        ]
        if self.feedback_mode != 'fcu':
            self.subscribers.extend([
                rospy.Subscriber(self.feedback_topic, Odometry, self.on_fused, queue_size=1, tcp_nodelay=True),
                rospy.Subscriber(self.estimator_status_topic, String, self.on_estimator, queue_size=1)])
        self.services = [
            rospy.Service(self.control_prefix+"/arm", Trigger, self.arm),
            rospy.Service(self.control_prefix+"/takeoff", Trigger, self.takeoff),
            rospy.Service(self.control_prefix+"/land", Trigger, self.land),
            rospy.Service(self.control_prefix+"/disarm", Trigger, self.disarm),
        ]
        self.timer = rospy.Timer(rospy.Duration(.05), self.tick)
        self.status_timer = rospy.Timer(rospy.Duration(.5), self.publish_status)
        rospy.on_shutdown(self.close_recording_on_shutdown)
        rospy.loginfo("ESKF position feedback ready; landing threshold %.1f V; idle until takeoff request",
                      self.core.landing_voltage)

    def _position(self, message, source):
        now = time.monotonic()
        age = (rospy.Time.now()-message.header.stamp).to_sec()
        if message.header.frame_id != "map" or not math.isfinite(age) or not -.02 <= age <= .30:
            return
        p = message.pose.pose.position
        try:
            with self.lock:
                self.core.set_position(source, now, [p.x, p.y, p.z],
                                       [message.pose.covariance[i] for i in (0, 7, 14)] if source == "fused" else None)
        except ValueError:
            return

    def on_raw(self, message):
        self._position(message, "raw")

    def on_fused(self, message):
        self._position(message, "fused")

    def on_estimator(self, message):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict):
                return
        except (ValueError, TypeError):
            return
        with self.lock:
            self.core.estimator = (time.monotonic(), value)

    def on_battery(self, message):
        with self.lock:
            self.core.battery = (time.monotonic(), float(message.voltage))

    def on_gnss(self, message):
        service = int(message.status.service)
        with self.lock:
            self.core.gnss = (time.monotonic(), (service >> 12) & 0xf, service & 0xff)

    def on_mode(self, message):
        with self.lock:
            self.base_mode = (time.monotonic(), int(message.data))

    def _checked_mode(self):
        if self.base_mode is None or time.monotonic()-self.base_mode[0] > 2.:
            raise FeedbackUnavailable("missing_or_stale_fcu_heartbeat")
        return self.base_mode[1]

    def _call(self, name):
        if not self.allow_flight_commands:
            raise FeedbackUnavailable('flight_commands_disabled')
        service = self.raw_prefix+"/"+name
        rospy.wait_for_service(service, timeout=2.)
        response = rospy.ServiceProxy(service, Trigger)()
        if not response.success:
            raise FeedbackUnavailable(response.message)
        return response.message

    def arm(self, _request):
        if not self.allow_flight_commands:
            return TriggerResponse(False, 'flight_commands_disabled')
        with self.command_lock:
            try:
                with self.lock:
                    self.core.prepare_takeoff(time.monotonic())
                    if self._checked_mode() & 0x80:
                        raise FeedbackUnavailable("motors_already_running")
                message = self._call("arm")
                return TriggerResponse(True, message)
            except (FeedbackUnavailable, rospy.ROSException, rospy.ServiceException) as error:
                return TriggerResponse(False, str(error))

    def takeoff(self, _request):
        if not self.allow_flight_commands:
            return TriggerResponse(False, 'flight_commands_disabled')
        with self.command_lock:
            with self.lock:
                if self.core.stage not in ('idle', 'landed'):
                    return TriggerResponse(False, 'flight_session_already_active')
            flight_requested = False
            arm_requested = False
            try:
                if not rospy.get_param(self.raw_prefix+"/square_control_enabled", False):
                    raise FeedbackUnavailable("position_target_bridge_not_enabled")
                with self.lock:
                    self.core.prepare_takeoff(time.monotonic())
                    if self._checked_mode() & 0x80:
                        raise FeedbackUnavailable("motors_already_running")
                    self.core.stage = "starting"
                # Open the actual bag before sending arm/takeoff. Calibration
                # already ran while idle; recording normally opens in <1 s.
                recording = ExperimentRecording(self.record_directory, 5., self.core.landing_voltage,
                                                feedback_mode=self.feedback_mode)
                recording.metadata['origin_map_m'] = self.core.origin.tolist()
                recording.metadata['feedback_topic'] = self.feedback_topic
                recording.metadata['estimator_status_topic'] = self.estimator_status_topic
                recording.metadata['control_prefix'] = self.control_prefix
                recording.metadata['esc_initialization_seconds'] = ESC_INITIALIZATION_SECONDS
                recording.metadata['acceleration_model_density'] = (self.core.estimator[1].get(
                    'acceleration_model_density') if self.core.estimator is not None else None)
                recording.__enter__()
                recording.require_running()
                with self.lock:
                    self.recording = recording
                    self.last_record_directory = str(recording.folder)
                    self.recording_error = None
                # A human request authorizes this one-click sequence. Services
                # remain idle at launch; read-only readiness never calls these.
                arm_requested = True
                self._call("arm")
                deadline = time.monotonic()+3.
                while not rospy.is_shutdown():
                    with self.lock:
                        self.core.checked_feedback(time.monotonic())
                        if self._checked_mode() & 0x01:
                            break
                    if time.monotonic() >= deadline:
                        raise FeedbackUnavailable("arm_interlock_not_confirmed")
                    rospy.sleep(.05)
                if rospy.is_shutdown():
                    raise FeedbackUnavailable("ros_shutdown")
                with self.lock:
                    self.core.reason = "esc_initializing"
                esc_deadline = time.monotonic()+ESC_INITIALIZATION_SECONDS
                while not rospy.is_shutdown():
                    with self.lock:
                        self.core.checked_feedback(time.monotonic())
                        mode = self._checked_mode()
                        if mode & 0x80:
                            raise FeedbackUnavailable("motors_running_before_takeoff")
                        if not mode & 0x01:
                            raise FeedbackUnavailable("interlock_closed_before_takeoff")
                    recording.require_running()
                    if time.monotonic() >= esc_deadline:
                        break
                    rospy.sleep(.05)
                if rospy.is_shutdown():
                    raise FeedbackUnavailable("ros_shutdown")
                flight_requested = True
                message = self._call("takeoff")
                with self.lock:
                    self.core.stage = "active"
                    self.core.checked_feedback(time.monotonic())
                    self.core.reason = {'fcu':'fcu_position_hold','legacy_kf':'legacy_kf_position_hold',
                                        'eskf':'eskf_position_hold'}[self.feedback_mode]
                    self.land_reason = None
                return TriggerResponse(True, message+"; "+self.feedback_mode+" hold at 1.0 m; recording: "+str(recording.folder))
            except (FeedbackUnavailable, OSError, rospy.ROSException, rospy.ServiceException) as error:
                with self.lock:
                    self.core.stage = "landing" if flight_requested else "idle"
                    if isinstance(error, OSError):
                        self.recording_error = str(error)
                    self.core.reason = str(error)
                    self.landing_pending = flight_requested
                    if flight_requested:
                        self.land_reason = str(error)
                        self.landing_started_at = time.monotonic()
                if not flight_requested:
                    if arm_requested:
                        try:
                            with self.lock:
                                motor_stopped = not self._checked_mode() & 0x80
                            if motor_stopped:
                                self._call("disarm")
                            else:
                                rospy.logerr("Pre-takeoff abort with motors reported running; "
                                             "automatic lock withheld, pilot must take over")
                        except (FeedbackUnavailable, rospy.ROSException,
                                rospy.ServiceException) as lock_error:
                            rospy.logerr("Pre-takeoff lock request failed: %s", lock_error)
                    self._finish_recording('takeoff_refused', str(error))
                return TriggerResponse(False, str(error))

    def land(self, _request):
        if not self.allow_flight_commands:
            return TriggerResponse(False, 'flight_commands_disabled')
        with self.command_lock:
            with self.lock:
                self.core.stage = "landing"
                self.core.reason = "operator_land"
                self.landing_pending = True
                self.landing_started_at = time.monotonic()
            return self._attempt_land()

    def disarm(self, _request):
        if not self.allow_flight_commands:
            return TriggerResponse(False, 'flight_commands_disabled')
        with self.command_lock:
            try:
                message = self._call("disarm")
                with self.lock:
                    self.core.stage = "idle"
                    self.core.reason = "operator_disarm"
                    self.landing_pending = False
                self._finish_recording('operator_disarm')
                return TriggerResponse(True, message)
            except (FeedbackUnavailable, rospy.ROSException, rospy.ServiceException) as error:
                return TriggerResponse(False, str(error))

    def _attempt_land(self):
        self.last_land_attempt = time.monotonic()
        try:
            message = self._call("land")
            return TriggerResponse(True, message)
        except (FeedbackUnavailable, rospy.ROSException, rospy.ServiceException) as error:
            rospy.logerr("Landing request uncertain; pilot must take over: %s", error)
            return TriggerResponse(False, str(error))
        finally:
            # NAV_LAND may restart vendor landing state when repeated. An RPC
            # result only describes transport, so never retry it automatically.
            # Keep stage=landing and keep recording until ground is observed.
            with self.lock:
                self.landing_pending = False

    def on_target(self, message):
        if message.header.frame_id != "map" or not 0. <= (rospy.Time.now()-message.header.stamp).to_sec() <= .5:
            return
        try:
            with self.lock:
                self.core.set_target(time.monotonic(), [message.point.x, message.point.y, message.point.z])
                if self.recording is not None:
                    targets = self.recording.metadata.setdefault('targets_map_m', [])
                    target = self.core.desired.tolist()
                    if not targets or target != targets[-1]:
                        targets.append(target)
        except (ValueError, FeedbackUnavailable) as error:
            rospy.logwarn_throttle(1., "ESKF target rejected: %s", error)

    def tick(self, _event):
        with self.lock:
            now = time.monotonic()
            feedback = self.core.selected_feedback()
            if (self.core.stage == "landing"
                    and self.base_mode is not None and now-self.base_mode[0] < 2.
                    and not self.base_mode[1] & 0x80 and self.core.origin is not None
                    and feedback is not None and now-feedback[0] < self.core.feedback_max_age
                    and abs(feedback[1][2]-self.core.origin[2]) < .15):
                self.core.stage = "landed"
                self.landing_pending = False
            if self.core.stage == "active":
                try:
                    self._checked_mode()
                    if self.recording is None:
                        raise FeedbackUnavailable('experiment_recording_missing')
                    try:
                        self.recording.require_running()
                    except OSError as error:
                        raise FeedbackUnavailable(str(error))
                    target = self.core.command(now)
                    message = PointStamped()
                    message.header.stamp = rospy.Time.now()
                    message.header.frame_id = "map"
                    message.point.x, message.point.y, message.point.z = map(float, target)
                    self.publisher.publish(message)
                    self.last_command = target.tolist()
                    self.command_count += 1
                except FeedbackUnavailable as error:
                    self.core.stage = "landing"
                    self.core.reason = self.land_reason = str(error)
                    self.landing_pending = True
                    self.landing_started_at = now
                    rospy.logerr("ESKF feedback requested landing: %s", error)
            dispatch_land = self.core.stage == 'landing' and self.landing_pending and now-self.last_land_attempt >= 1.
            if (self.core.stage == 'landing' and self.landing_started_at is not None
                    and now-self.landing_started_at > 10.):
                rospy.logerr_throttle(5., 'Landing not confirmed after 10 s; pilot must take over. '
                                     'Automatic NAV_LAND resend is disabled.')
            # Continue acquisition while landing remains unconfirmed. Closing
            # after a fixed minute would lose the remainder of an actual flight.
            finish = self.recording is not None and self.core.stage == 'landed'
        if dispatch_land and self.command_lock.acquire(blocking=False):
            try:
                self._attempt_land()
            finally:
                self.command_lock.release()
        if finish and self.command_lock.acquire(blocking=False):
            try:
                self._finish_recording('landed_observed', self.land_reason)
            finally:
                self.command_lock.release()

    def _finish_recording(self, outcome, error=None):
        with self.lock:
            recording, self.recording = self.recording, None
        if recording is not None:
            try:
                recording.finish(outcome, error)
            except OSError as failure:
                self.recording_error = str(failure)
                rospy.logerr('Could not finalize experiment recording: %s', failure)

    def close_recording_on_shutdown(self):
        self._finish_recording('controller_shutdown')

    def publish_status(self, _event):
        with self.lock:
            ready = True
            try:
                self.core.checked_feedback(time.monotonic())
                self._checked_mode()
            except FeedbackUnavailable as error:
                ready, readiness_reason = False, str(error)
            else:
                readiness_reason = "ready"
            status = dict(stage=self.core.stage, ready=ready and self.allow_flight_commands,
                          data_ready=ready, readiness_reason=readiness_reason,
                          feedback_mode=self.feedback_mode,
                          comparison_group={'fcu':'A','legacy_kf':'B','eskf':'C'}[self.feedback_mode],
                          allow_flight_commands=self.allow_flight_commands, command_topic=self.command_topic,
                          feedback_topic=self.feedback_topic, estimator_status_topic=self.estimator_status_topic,
                          landing_voltage=self.core.landing_voltage,
                          takeoff_height=self.core.takeoff_height, one_click_takeoff=self.allow_flight_commands,
                          esc_initialization_seconds=ESC_INITIALIZATION_SECONDS,
                          reason=self.core.reason, last_land_reason=self.land_reason,
                          automatic_landing_resend=False,
                          landing_confirmation_pending=self.core.stage == 'landing',
                          landing_confirmation_overdue=(self.core.stage == 'landing'
                              and self.landing_started_at is not None
                              and time.monotonic()-self.landing_started_at > 10.),
                          landing_pending=self.landing_pending, target_commands=self.command_count,
                          recording_active=self.recording is not None,
                          recording_directory=self.last_record_directory, recording_error=self.recording_error,
                          desired_position=self.core.desired.tolist() if self.core.desired is not None else None,
                          last_compensated_target=self.last_command)
            self.status_publisher.publish(String(data=json.dumps(status, sort_keys=True)))


def main():
    rospy.init_node("eskf_position_control")
    EskfPositionControlNode()
    rospy.spin()


if __name__ == "__main__":
    main()
