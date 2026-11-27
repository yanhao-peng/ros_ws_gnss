#!/usr/bin/env python3
"""Verify square control MAVLink frames with a fake FCU pseudo-terminal."""

import os
import pty
import signal
import struct
import subprocess
import tempfile
import time
import xmlrpc.client

import rospy
from geometry_msgs.msg import PointStamped
from std_msgs.msg import UInt8, UInt32
from std_srvs.srv import Trigger


def mavlink_v1(message_id, payload, crc_extra):
    header = bytes([len(payload), 0, 1, 1, message_id])
    crc = 0xffff
    for byte in header+payload+bytes([crc_extra]):
        tmp = byte ^ (crc & 0xff)
        tmp ^= (tmp << 4) & 0xff
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
    return b'\xfe'+header+payload+struct.pack('<H', crc)


def heartbeat(base=8, status=32):
    return mavlink_v1(0, struct.pack('<IBBBBB', 3, 1, 0, base, status, 3), 50)


def pose():
    # Controller message 101 position is in centimeters; yaw in radians.
    return mavlink_v1(101, struct.pack('<Qffffff', 0, 0, 0, 0, 0, 0, .3), 102)


def main():
    radius = float(os.environ.get('SQUARE_TEST_RADIUS', '6.8'))
    with tempfile.TemporaryDirectory(prefix='pi_square_test_') as folder:
        serial_path = os.path.join(folder, 'serial')
        env = dict(os.environ, ROS_MASTER_URI='http://127.0.0.1:11324',
                   ROS_IP='127.0.0.1', ROS_HOME=os.path.join(folder, 'ros_home'),
                   ROS_LOG_DIR=os.path.join(folder, 'logs'))
        os.environ.update(env)
        with open(os.path.join(folder, 'launch.log'), 'w') as log:
            proc = subprocess.Popen(
                ['roslaunch', '--port', '11324', 'fcu_core',
                 'fcu_pi_uart_square.launch', 'serial_port:='+serial_path,
                 'square_max_radius:='+str(radius)],
                env=env, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True)
            master_fd = None
            pending = bytearray()
            try:
                master = xmlrpc.client.ServerProxy(env['ROS_MASTER_URI'])
                deadline = time.monotonic()+15
                while time.monotonic() < deadline:
                    if proc.poll() is not None:
                        raise AssertionError('square roslaunch exited')
                    try:
                        if master.getPid('/pi_square_test')[0] == 1:
                            break
                    except OSError:
                        pass
                    time.sleep(.1)
                else:
                    raise AssertionError('ROS master not ready')
                rospy.init_node('pi_square_test', disable_signals=True)
                rospy.wait_for_service('/fcu_bridge_001/arm', timeout=15)
                assert rospy.get_param('/fcu_bridge_001/square_control_enabled')
                subscribers = master.getSystemState('/pi_square_test')[2][1]
                bridge_topics = [topic for topic, nodes in subscribers
                                 if '/fcu_bridge_001' in nodes]
                assert bridge_topics == ['/fcu_bridge_001/square_target'], bridge_topics
                arm = rospy.ServiceProxy('/fcu_bridge_001/arm', Trigger)
                takeoff = rospy.ServiceProxy('/fcu_bridge_001/takeoff', Trigger)
                state = {}
                state_subs = [
                    rospy.Subscriber('/fcu_bridge_001/fcu_base_mode', UInt8,
                                     lambda message: state.update(base=message.data),
                                     queue_size=10),
                    rospy.Subscriber('/fcu_bridge_001/fcu_custom_mode', UInt32,
                                     lambda message: state.update(custom=message.data),
                                     queue_size=10),
                    rospy.Subscriber('/fcu_bridge_001/fcu_system_status', UInt8,
                                     lambda message: state.update(status=message.data),
                                     queue_size=10),
                ]
                assert len(state_subs) == 3
                target_pub = rospy.Publisher('/fcu_bridge_001/square_target',
                                             PointStamped, queue_size=1)
                master_fd, slave_fd = pty.openpty()
                os.symlink(os.ttyname(slave_fd), serial_path)
                os.set_blocking(master_fd, False)
                os.close(slave_fd)
                time.sleep(1.0)

                def read_frames():
                    try:
                        pending.extend(os.read(master_fd, 65536))
                    except BlockingIOError:
                        pass
                    frames = []
                    while pending:
                        if pending[0] not in (0xfe, 0xfd):
                            del pending[0]
                            continue
                        v2 = pending[0] == 0xfd
                        header_len = 10 if v2 else 6
                        if len(pending) < header_len:
                            break
                        length = header_len+pending[1]+2
                        if v2 and pending[2] & 1:
                            length += 13
                        if len(pending) < length:
                            break
                        mid = int.from_bytes(pending[7:10], 'little') if v2 else pending[5]
                        payload = bytes(pending[header_len:header_len+pending[1]])
                        frames.append((mid, payload))
                        del pending[:length]
                    return frames

                def wait_frame(mid, timeout=3.0):
                    until = time.monotonic()+timeout
                    while time.monotonic() < until:
                        for item in read_frames():
                            if item[0] == mid:
                                return item[1]
                        time.sleep(.02)
                    raise AssertionError('missing MAVLink message {}'.format(mid))

                test_mode = [8, 32]
                def send_observation():
                    os.write(master_fd, heartbeat(*test_mode))
                    os.write(master_fd, pose())
                    time.sleep(.08)

                # Clear bridge's initial five-second target-send guard.
                time.sleep(5.2)
                send_observation()
                deadline = time.monotonic()+2
                while time.monotonic() < deadline and state != {
                        'base': 8, 'custom': 3, 'status': 32}:
                    time.sleep(.02)
                assert state == {'base': 8, 'custom': 3, 'status': 32}, state
                assert not takeoff().success, 'takeoff must need an arm request'
                assert arm().success
                wait_frame(11)
                send_observation()
                assert takeoff().success
                takeoff_payload = wait_frame(76)
                assert struct.unpack_from('<H', takeoff_payload, 28)[0] == 22
                test_mode[:] = [169, 16]  # Actual vendor takeoff phase.

                def publish(x, y, z):
                    message = PointStamped()
                    message.header.frame_id = 'map'
                    message.header.stamp = rospy.Time.now()
                    message.point.x, message.point.y, message.point.z = x, y, z
                    target_pub.publish(message)

                send_observation()
                publish(1.5, 2.0, 1.0)
                target_payload = wait_frame(84)
                x, y, z = struct.unpack_from('<fff', target_payload, 4)
                assert abs(x-1.5) < 1e-5 and abs(y+2.0) < 1e-5 and abs(z-1) < 1e-5
                assert abs(struct.unpack_from('<f', target_payload, 40)[0]-.3) < 1e-5
                assert target_payload[52] == 0, 'vendor global-frame mode expected'

                if radius >= 8.5:
                    send_observation()
                    publish(5.2, 4.9, 1.08)
                    corner = wait_frame(84)
                    x, y, z = struct.unpack_from('<fff', corner, 4)
                    assert abs(x-5.2) < 1e-5 and abs(y+4.9) < 1e-5 and abs(z-1.08) < 1e-5

                send_observation()
                publish(radius+1.0, 0.0, 1.0)
                time.sleep(.3)
                assert all(mid != 84 for mid, _ in read_frames()), 'far target must be blocked'
                # The watchdog must cancel targets but defer NAV_LAND while
                # the vendor FCU is still taking off. Service repeats share it.
                until = time.monotonic()+2.0
                while time.monotonic()<until:
                    send_observation()
                    assert not any(mid==76 and struct.unpack_from('<H', payload, 28)[0]==21
                                   for mid,payload in read_frames()), 'land sent during takeoff'
                land = rospy.ServiceProxy('/fcu_bridge_001/land', Trigger)
                assert land().success and land().success
                assert not any(mid==76 and struct.unpack_from('<H', payload, 28)[0]==21
                               for mid,payload in read_frames()), 'duplicate pending land sent'
                test_mode[:] = [169, 32]
                send_observation()
                land_payload = wait_frame(76, timeout=2.5)
                assert struct.unpack_from('<H', land_payload, 28)[0] == 21, (
                    'missing watchdog landing command')
                assert land().success and land().success
                send_observation()
                time.sleep(.25)
                assert not any(mid==76 and struct.unpack_from('<H', payload, 28)[0]==21
                               for mid,payload in read_frames()), 'NAV_LAND was sent twice'
                publish(1.0, 1.0, 1.0)
                time.sleep(.2)
                assert all(mid != 84 for mid, _ in read_frames()), (
                    'target sent after watchdog disabled square session')
                # A new, separately armed flight resets the one-shot gate.
                disarm = rospy.ServiceProxy('/fcu_bridge_001/disarm', Trigger)
                assert disarm().success
                wait_frame(11)
                test_mode[:] = [8, 32]
                send_observation()
                assert arm().success
                wait_frame(11)
                send_observation()
                assert takeoff().success
                assert struct.unpack_from('<H', wait_frame(76), 28)[0] == 22
                test_mode[:] = [169, 16]
                send_observation()
                test_mode[:] = [169, 32]
                send_observation()
                assert land().success
                assert struct.unpack_from('<H', wait_frame(76), 28)[0] == 21
                assert land().success
                send_observation()
                assert not any(mid==76 and struct.unpack_from('<H', payload, 28)[0]==21
                               for mid,payload in read_frames()), 'normal landing was resent'
                print('PASS: gated takeoff, ROS-to-FCU axes, yaw hold, bounds, and '
                      'deferred one-shot watchdog/service landing without duplicate frames')
            finally:
                if master_fd is not None:
                    os.close(master_fd)
                rospy.signal_shutdown('test complete')
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGINT)
                    try:
                        proc.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGTERM)
                        proc.wait(timeout=5)


if __name__ == '__main__':
    main()
