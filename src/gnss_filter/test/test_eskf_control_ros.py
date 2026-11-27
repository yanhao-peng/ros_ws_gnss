#!/usr/bin/env python3
"""Isolated ROS control test. Fake services only; no FCU UART or live master."""
import json
import argparse
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import xmlrpc.client

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, NavSatFix
from std_msgs.msg import String, UInt8
from geometry_msgs.msg import PointStamped
from std_srvs.srv import Trigger, TriggerResponse


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['fcu', 'legacy_kf', 'eskf'], default='eskf')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    env = dict(os.environ, ROS_MASTER_URI="http://127.0.0.1:11334", ROS_IP="127.0.0.1",
               ROS_HOME="/validation/results/control_ros_home")
    os.environ.update(env)
    calls, mode, battery = [], [0], [7.5]
    arm_times, gnss_fix, land_failures = [], [2], [0]
    running, fused_enabled, raw_enabled, targets, status = [True], [True], [True], [], {}
    record_root = Path('/validation/results/control_recordings_'+args.mode)
    master_process = subprocess.Popen(["roscore", "-p", "11334"], env=env,
                                      stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
                                      start_new_session=True)
    node = None
    try:
        master = xmlrpc.client.ServerProxy(env["ROS_MASTER_URI"])
        deadline = time.monotonic()+15.
        while time.monotonic() < deadline:
            try:
                if master.getPid("/isolated_test")[0] == 1:
                    break
            except OSError:
                pass
            time.sleep(.1)
        else:
            raise AssertionError("test master not ready")
        rospy.init_node("eskf_control_test", disable_signals=True)
        rospy.set_param("/fcu_bridge_001/square_control_enabled", True)
        def handle(name):
            def callback(_request):
                calls.append(name)
                if name == "arm":
                    assert list(record_root.rglob('*.bag.active')), 'arm happened before recording opened'
                    mode[0] = 1
                    arm_times.append(time.monotonic())
                elif name == "takeoff":
                    assert time.monotonic()-arm_times[-1] >= 5., 'takeoff preceded ESC initialization'
                    gnss_fix[0] = 1  # Moving aircraft clears vendor stationary flag.
                    mode[0] = 169  # Fresh heartbeat reports motors running.
                elif name == "disarm":
                    mode[0] = 0
                elif name == 'land' and land_failures[0]:
                    land_failures[0]-=1
                    raise rospy.ServiceException('simulated ambiguous transport reply')
                return TriggerResponse(True, "fake_"+name)
            return callback
        services = [rospy.Service("/fcu_bridge_001/"+name, Trigger, handle(name))
                    for name in ("arm", "takeoff", "land", "disarm")]
        publishers = {
            "raw": rospy.Publisher("/odom_global_001", Odometry, queue_size=1),
            "fused": rospy.Publisher("/odom_global_ekf" if args.mode == 'legacy_kf' else "/odom_global_eskf", Odometry, queue_size=1),
            "status": rospy.Publisher("/imu_position_ekf/status" if args.mode == 'legacy_kf' else "/imu_position_eskf/status", String, queue_size=1),
            "battery": rospy.Publisher("/battery_state", BatteryState, queue_size=1),
            "gnss": rospy.Publisher("/gnss_global_001", NavSatFix, queue_size=1),
            "mode": rospy.Publisher("/fcu_bridge_001/fcu_base_mode", UInt8, queue_size=1),
        }
        subscribers = [
            rospy.Subscriber("/fcu_bridge_001/square_target", PointStamped, lambda m: targets.append(m), queue_size=10),
            rospy.Subscriber("/eskf_control/status", String, lambda m: status.update(json.loads(m.data)), queue_size=1)]
        def publish():
            while running[0] and not rospy.is_shutdown():
                for name, xyz in (("raw", [.2, -.1, .08]), ("fused", [0., 0., 0.])):
                    if name == "fused" and not fused_enabled[0]:
                        continue
                    if name == 'raw' and not raw_enabled[0]:
                        continue
                    message = Odometry()
                    message.header.stamp = rospy.Time.now()
                    message.header.frame_id = "map"
                    message.pose.pose.orientation.w = 1.
                    p = message.pose.pose.position
                    p.x, p.y, p.z = xyz
                    for axis in (0, 7, 14):
                        message.pose.covariance[axis] = .0009
                    publishers[name].publish(message)
                publishers["status"].publish(String(data=json.dumps(dict(
                    model='imu_position_ekf_9' if args.mode == 'legacy_kf' else "inertial_eskf_15",
                    mode="running", numerical_faults=0, calibration_progress=1.))))
                b = BatteryState()
                b.voltage = battery[0]
                publishers["battery"].publish(b)
                g = NavSatFix()
                g.status.service = (gnss_fix[0] << 12) | 12
                publishers["gnss"].publish(g)
                publishers["mode"].publish(UInt8(data=mode[0]))
                time.sleep(.02)
        thread = threading.Thread(target=publish, daemon=True)
        thread.start()
        node = subprocess.Popen(["python3", str(root/"scripts/eskf_position_control_node.py"),
                                 '_record_directory:='+str(record_root), '_feedback_mode:='+args.mode], env=env,
                                stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, start_new_session=True)
        rospy.wait_for_service("/eskf_control/takeoff", timeout=15.)
        deadline = time.monotonic()+5.
        while not status.get("ready") and time.monotonic() < deadline:
            time.sleep(.05)
        assert status.get("ready"), status
        assert calls == [] and targets == [], "startup must be command-free"
        takeoff = rospy.ServiceProxy("/eskf_control/takeoff", Trigger)
        started = time.monotonic()
        result = takeoff()
        assert result.success, result
        takeoff_latency = time.monotonic()-started
        assert 5. <= takeoff_latency < 10., 'ESC initialization timing: '+str(takeoff_latency)
        time.sleep(.3)
        assert calls[:2] == ["arm", "takeoff"], calls
        assert not takeoff().success, 'duplicate takeoff should be rejected without stopping hold'
        assert targets
        p = targets[-1].point
        assert max(abs(p.x-.2), abs(p.y+.1), abs(p.z-1.08)) < 1e-6
        waypoint = rospy.Publisher("/eskf_control/target", PointStamped, queue_size=1)
        deadline = time.monotonic()+2.
        while not waypoint.get_num_connections() and time.monotonic() < deadline:
            time.sleep(.05)
        message = PointStamped()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = "map"
        message.point.x, message.point.y, message.point.z = 5., 5., 1.
        waypoint.publish(message)
        time.sleep(.2)
        p = targets[-1].point
        expected = [5., 5., 1.] if args.mode == 'fcu' else [5.2, 4.9, 1.08]
        assert max(abs(a-b) for a,b in zip([p.x,p.y,p.z],expected)) < 1e-6, p
        battery[0] = 6.0
        time.sleep(.2)
        assert "land" not in calls, calls
        battery[0] = 5.1
        deadline = time.monotonic()+2.
        while "land" not in calls and time.monotonic() < deadline:
            time.sleep(.05)
        assert calls.count("land") == 1, calls
        before = len(targets)
        # The vendor FCU may restart landing when NAV_LAND is repeated.
        # Queue acknowledgement must not trigger automatic command resends.
        # Unconfirmed landing still keeps the bag open and blocks takeoff.
        time.sleep(2.2)
        assert calls.count('land')==1,calls
        assert len(targets) == before, "position stream must stop during landing"
        assert status.get('stage')=='landing' and status.get('recording_active'),status
        assert status.get('landing_confirmation_pending') and not status.get('automatic_landing_resend'),status
        assert 'disarm' not in calls,'never lock motors just because land was queued'
        assert not takeoff().success,'no new flight while landing is unconfirmed'
        mode[0] = 1  # Only now does synthetic telemetry report motors stopped.
        battery[0] = 7.5
        gnss_fix[0] = 2
        deadline=time.monotonic()+5.
        while (status.get('stage')!='landed' or status.get('recording_active')) and time.monotonic()<deadline:time.sleep(.05)
        assert status.get('stage')=='landed' and not status.get('recording_active'),status
        assert takeoff().success
        previous_lands=calls.count('land')
        land_failures[0]=1
        if args.mode == 'fcu':raw_enabled[0] = False
        else:fused_enabled[0] = False
        deadline = time.monotonic()+2.
        while calls.count("land") <= previous_lands and time.monotonic() < deadline:
            time.sleep(.05)
        assert calls.count("land") > previous_lands, calls
        time.sleep(2.2)
        assert calls.count('land')==previous_lands+1,'ambiguous reply must not cause automatic resend: '+str(calls)
        assert status.get('stage')=='landing' and status.get('recording_active'),status
        # Losing GNSS while the ESC initializes must prevent takeoff and
        # request lock while telemetry still proves the motors are stopped.
        fused_enabled[0] = True
        raw_enabled[0] = True
        gnss_fix[0] = 2
        mode[0] = 1
        rospy.ServiceProxy('/eskf_control/disarm', Trigger)()
        time.sleep(.3)
        takeoffs_before = calls.count('takeoff')
        arms_before = calls.count('arm')
        def drop_fix_after_arm():
            deadline = time.monotonic()+5.
            while calls.count('arm') == arms_before and time.monotonic() < deadline:
                time.sleep(.01)
            gnss_fix[0] = 0
        fault = threading.Thread(target=drop_fix_after_arm, daemon=True)
        fault.start()
        refused = takeoff()
        fault.join(timeout=1.)
        assert not refused.success and 'gnss_fix_not_ready' in refused.message, refused
        assert calls.count('takeoff') == takeoffs_before, calls
        assert calls[-1] == 'disarm' and mode[0] == 0, calls
        recordings = list(record_root.rglob('flight.bag'))
        assert recordings and any(path.stat().st_size > 1000 for path in recordings)
        print("PASS {}: no boot commands; record before arm; ESC startup wait {:.3f}s; selected feedback; 5m corner; 5.1V landing; stale-feedback landing; GNSS loss before takeoff re-locks; saved bag".format(args.mode,takeoff_latency))
    finally:
        running[0] = False
        rospy.signal_shutdown("isolated test complete")
        for process in (node, master_process):
            if process is not None and process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5.)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5.)


if __name__ == "__main__":
    main()
