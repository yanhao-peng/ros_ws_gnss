#!/usr/bin/env python3
"""Exercise the built serial bridge using real MAVLink frames over a PTY.

Run after sourcing devel/setup.bash. No flight-controller hardware is needed.
"""
import math
import os
import pty
import signal
import struct
import subprocess
import tempfile
import time
import xmlrpc.client

import rospy
from sensor_msgs.msg import Imu

CRC_EXTRA = {0: 50, 26: 170, 31: 246, 101: 102, 105: 93}


def frame(msgid, payload):
    header = bytes([len(payload), 0, 1, 1, msgid])
    crc = 0xffff
    for byte in header + payload + bytes([CRC_EXTRA[msgid]]):
        tmp = byte ^ (crc & 0xff)
        tmp ^= (tmp << 4) & 0xff
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
    return b'\xfe' + header + payload + struct.pack('<H', crc)


HEARTBEAT = frame(0, struct.pack('<IBBBBB', 0, 1, 0, 0, 3, 3))
SCALED = frame(26, struct.pack('<I9h', 100, 1000, 2000, -9000, 100, 200, -300, 0, 0, 0))
ATTITUDE = frame(31, struct.pack('<I7f', 100, math.sqrt(2), 0, 0, math.sqrt(2), 0, 0, 0))
NEGATED_ATTITUDE = frame(31, struct.pack('<I7f', 100, -math.sqrt(2), 0, 0, -math.sqrt(2), 0, 0, 0))
LARGE_ATTITUDE = frame(31, struct.pack('<I7f', 100, 1e30, 0, 0, 1e30, 0, 0, 0))
BAD_ATTITUDE = frame(31, struct.pack('<I7f', 100, float('nan'), 0, 0, 1, 0, 0, 0))
INVALID_ATTITUDE = frame(31, struct.pack('<I7f', 100, *([0] * 7)))
VISION = frame(101, struct.pack('<Q6f', 100000, 0, 0, 0, 0, 0, math.pi / 3))
BAD_VISION = frame(101, struct.pack('<Q6f', 100000, 0, 0, 0, float('nan'), 0, 0))
HIGHRES = frame(105, struct.pack('<Q13fH', 100000, 1, 2, -9, .1, .2, -.3, 0, 0, 0, 0, 0, 0, 0, 63))
BAD_HIGHRES = frame(105, struct.pack('<Q13fH', 100000, float('nan'), 2, -9, .1, .2, -.3, 0, 0, 0, 0, 0, 0, 0, 63))


def main():
    samples = []
    received = bytearray()
    master_fd = None
    with tempfile.TemporaryDirectory(prefix='fcu_usb_test_') as folder:
        port = os.path.join(folder, 'serial')
        env = dict(os.environ, ROS_MASTER_URI='http://127.0.0.1:11322', ROS_IP='127.0.0.1',
                   ROS_LOG_DIR=os.path.join(folder, 'logs'), ROS_HOME=os.path.join(folder, 'ros_home'))
        os.environ.update(env)
        with open('/tmp/fcu_usb_integration.log', 'w') as log:
            proc = subprocess.Popen(['roslaunch', '--port', '11322', 'fcu_core', 'fcu_pi_uart.launch',
                                     'serial_port:=' + port], env=env, stdout=log,
                                    stderr=subprocess.STDOUT, start_new_session=True)
            try:
                master = xmlrpc.client.ServerProxy(env['ROS_MASTER_URI'])
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline:
                    if proc.poll() is not None:
                        raise AssertionError('roslaunch exited; inspect /tmp/fcu_usb_integration.log')
                    try:
                        if master.getPid('/usb_test')[0] == 1:
                            break
                    except OSError:
                        pass
                    time.sleep(.1)
                else:
                    raise AssertionError('ROS master did not start')
                rospy.init_node('usb_imu_test', disable_signals=True)
                sub = rospy.Subscriber('/imu_global_001', Imu, samples.append, queue_size=500)
                time.sleep(1.5)
                assert proc.poll() is None, 'node must wait for a missing serial device'

                def attach():
                    nonlocal master_fd
                    master_fd, slave_fd = pty.openpty()
                    os.symlink(os.ttyname(slave_fd), port)
                    os.set_blocking(master_fd, False)
                    os.close(slave_fd)
                    time.sleep(1.2)

                def pump(packet=SCALED, duration=.2):
                    deadline = time.monotonic() + duration
                    while time.monotonic() < deadline:
                        os.write(master_fd, packet)
                        time.sleep(.02)
                        try:
                            received.extend(os.read(master_fd, 65536))
                        except BlockingIOError:
                            pass

                attach()
                pump(HEARTBEAT + SCALED, .5)
                assert samples, 'scaled IMU not published after device appeared'
                msg = samples[-1]
                assert msg.header.frame_id == 'imu_link'
                assert msg.orientation_covariance[0] == -1
                assert (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z) == (1, -2, 9)
                assert (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z) == (.1, -.2, .3)
                assert all(b.header.stamp > a.header.stamp for a, b in zip(samples, samples[1:]))

                pump(ATTITUDE + SCALED)
                msg = samples[-1]
                assert msg.orientation_covariance[0] == 0
                assert abs(msg.orientation.w - math.sqrt(.5)) < 1e-6
                assert abs(msg.orientation.z + math.sqrt(.5)) < 1e-6
                before = msg.orientation
                pump(NEGATED_ATTITUDE + SCALED)
                after = samples[-1].orientation
                assert before.w*after.w + before.x*after.x + before.y*after.y + before.z*after.z > .999999, 'equivalent quaternion sign must stay continuous'
                pump(LARGE_ATTITUDE + SCALED)
                assert samples[-1].orientation_covariance[0] == 0
                after = samples[-1].orientation
                assert abs(after.w**2 + after.x**2 + after.y**2 + after.z**2 - 1) < 1e-12
                pump(BAD_ATTITUDE + SCALED)
                assert samples[-1].orientation_covariance[0] == -1
                pump(ATTITUDE + SCALED)
                pump(SCALED, 1.3)
                assert samples[-1].orientation_covariance[0] == -1, 'stale attitude must be marked unavailable'
                pump(ATTITUDE + SCALED)
                pump(INVALID_ATTITUDE + SCALED)
                assert samples[-1].orientation_covariance[0] == -1, 'zero quaternion must be rejected'

                pump(HIGHRES)
                assert samples[-1].header.frame_id == 'imu_link'
                assert (samples[-1].linear_acceleration.x, samples[-1].linear_acceleration.y,
                        samples[-1].linear_acceleration.z) == (1, -2, 9)
                count = len(samples)
                pump(SCALED, .2)
                assert len(samples) == count, 'scaled duplicates must be suppressed while highres is fresh'
                pump(SCALED, 1.2)
                assert len(samples) > count, 'scaled stream must resume when highres stops'
                count = len(samples)
                pump(BAD_HIGHRES)
                assert len(samples) == count, 'nonfinite IMU must not be published'
                pump(SCALED)
                assert len(samples) > count, 'invalid highres must not suppress valid scaled IMU'

                # Known 90-degree rotations verify all three axis directions.
                half = math.sqrt(.5)
                for angles, expected in [((math.pi/2, 0, 0), (half, half, 0, 0)),
                                         ((0, math.pi/2, 0), (half, 0, -half, 0)),
                                         ((0, 0, math.pi/2), (half, 0, 0, -half))]:
                    packet = frame(101, struct.pack('<Q6f', 100000, 0, 0, 0, *angles))
                    pump(packet + SCALED)
                    msg = samples[-1]
                    actual = (msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z)
                    assert msg.orientation_covariance[0] == 0
                    assert abs(sum(a*b for a, b in zip(actual, expected))) > .999999

                before = None
                for yaw in (math.radians(179), math.radians(-179)):
                    packet = frame(101, struct.pack('<Q6f', 100000, 0, 0, 0, 0, 0, yaw))
                    pump(packet + SCALED)
                    q = samples[-1].orientation
                    actual = (q.w, q.x, q.y, q.z)
                    if before is not None:
                        assert sum(a*b for a, b in zip(before, actual)) > .99, 'yaw crossing +/-180 degrees must not flip quaternion sign'
                    before = actual

                # Expire the wrapped attitude so subsequent checks start from
                # a fresh sign convention rather than a chosen hemisphere.
                pump(SCALED, 1.3)

                pump(VISION + SCALED)
                msg = samples[-1]
                assert msg.orientation_covariance[0] == 0, 'vendor Euler attitude must fill orientation'
                assert abs(msg.orientation.w - math.cos(math.pi/6)) < 1e-6
                assert abs(msg.orientation.z + .5) < 1e-6
                pump(ATTITUDE + VISION + SCALED)
                assert abs(samples[-1].orientation.z + math.sqrt(.5)) < 1e-6, 'fresh native quaternion must take priority'
                pump(VISION + SCALED, 1.3)
                assert abs(samples[-1].orientation.z + .5) < 1e-6, 'vendor fallback must resume when native attitude expires'
                pump(BAD_VISION + SCALED)
                assert samples[-1].orientation_covariance[0] == -1, 'nonfinite Euler attitude must be rejected'
                pump(VISION + SCALED)
                pump(SCALED, 1.3)
                assert samples[-1].orientation_covariance[0] == -1, 'vendor attitude must also expire'
                pump(VISION + SCALED)
                assert samples[-1].orientation_covariance[0] == 0

                os.close(master_fd)
                master_fd = None
                os.unlink(port)
                time.sleep(1.2)
                attach()
                count = len(samples)
                pump(HEARTBEAT + SCALED, .6)
                assert len(samples) > count, 'stream must recover after unplug/replug'
                assert samples[-1].orientation_covariance[0] == -1

                # No control inputs are subscribed in telemetry-only mode.
                state = master.getSystemState('/usb_test')[2]
                for topic, nodes in state[1]:
                    if '/fcu_bridge_001' in nodes:
                        assert topic in ('/rosout', '/clock'), 'unexpected control subscription: ' + topic

                # Parse outbound MAVLink v1/v2 frames and whitelist telemetry traffic.
                ids = []
                requests = []
                telemetry_heartbeat_checked = False
                while received:
                    if received[0] not in (0xfe, 0xfd):
                        del received[0]
                        continue
                    v2 = received[0] == 0xfd
                    hlen = 10 if v2 else 6
                    if len(received) < hlen:
                        break
                    length = hlen + received[1] + 2 + (13 if v2 and received[2] & 1 else 0)
                    if len(received) < length:
                        break
                    msgid = int.from_bytes(received[7:10], 'little') if v2 else received[5]
                    sender_system = received[5] if v2 else received[3]
                    payload = bytes(received[hlen:hlen+received[1]])
                    ids.append(msgid)
                    assert msgid in (0, 4, 66, 76), 'non-telemetry transmission: ' + str(msgid)
                    if msgid == 0:
                        assert sender_system == 253, 'telemetry launch must avoid vendor force-autonomy sysid 254'
                        assert len(payload) >= 9
                        assert payload[4] == 18, 'telemetry launch must identify as onboard controller for GPIO IMU'
                        assert payload[6] == 0, 'telemetry heartbeat must not advertise control mode flags'
                        telemetry_heartbeat_checked = True
                    if msgid == 76:
                        payload = payload.ljust(33, b'\0')
                        assert struct.unpack_from('<H', payload, 28)[0] == 511
                        assert payload[30:32] == bytes([1, 1])
                        requests.append(struct.unpack_from('<ff', payload))
                    del received[:length]
                assert 0 in ids
                assert telemetry_heartbeat_checked
                assert (26.0, 5000.0) in requests
                assert (31.0, 5000.0) in requests
                assert (105.0, 5000.0) in requests
                assert requests.count((26.0, 5000.0)) >= 2, 'IMU requests must be sent again after reconnect'
                print('PASS: Pi UART launch, startup wait, units, three attitude axes, quaternion normalization/sign continuity/yaw wrap, stale/invalid attitude, highres fallback, vendor Euler attitude and native priority, nonfinite rejection, reconnection, safe onboard telemetry identity, telemetry-only traffic')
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
