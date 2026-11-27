#!/usr/bin/env python3
"""Check Pi takeoff services and exact MAVLink frames over a pseudo-terminal."""

import os
import pty
import signal
import struct
import subprocess
import tempfile
import time
import xmlrpc.client

import rospy
from rosgraph_msgs.msg import Log
from std_srvs.srv import Trigger


def heartbeat_frame():
    payload = struct.pack('<IBBBBB', 0, 1, 0, 0, 3, 3)
    header = bytes([len(payload), 0, 1, 1, 0])
    crc = 0xffff
    for byte in header + payload + bytes([50]):
        tmp = byte ^ (crc & 0xff)
        tmp ^= (tmp << 4) & 0xff
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
    return b'\xfe' + header + payload + struct.pack('<H', crc)


def command_ack_frame(command, result):
    payload = struct.pack('<HB', command, result)
    header = bytes([len(payload), 0, 1, 1, 77])
    crc = 0xffff
    for byte in header + payload + bytes([143]):
        tmp = byte ^ (crc & 0xff)
        tmp ^= (tmp << 4) & 0xff
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
    return b'\xfe' + header + payload + struct.pack('<H', crc)


def main():
    with tempfile.TemporaryDirectory(prefix='pi_takeoff_test_') as folder:
        port = os.path.join(folder, 'serial')
        environment = dict(os.environ, ROS_MASTER_URI='http://127.0.0.1:11323',
                           ROS_IP='127.0.0.1', ROS_HOME=os.path.join(folder, 'ros_home'),
                           ROS_LOG_DIR=os.path.join(folder, 'logs'))
        os.environ.update(environment)
        with open(os.path.join(folder, 'launch.log'), 'w') as log:
            proc = subprocess.Popen(
                ['roslaunch', '--port', '11323', 'fcu_core',
                 'fcu_pi_uart_takeoff.launch', 'serial_port:=' + port],
                env=environment, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True)
            master_fd = None
            pending = bytearray()
            try:
                master = xmlrpc.client.ServerProxy(environment['ROS_MASTER_URI'])
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline:
                    if proc.poll() is not None:
                        raise AssertionError('roslaunch exited before ROS master started')
                    try:
                        if master.getPid('/pi_takeoff_test')[0] == 1:
                            break
                    except OSError:
                        pass
                    time.sleep(.1)
                else:
                    raise AssertionError('ROS master did not start')
                rospy.init_node('pi_takeoff_test', disable_signals=True)
                ros_messages = []
                rospy.Subscriber('/rosout', Log,
                                 lambda message: ros_messages.append(message.msg),
                                 queue_size=20)
                rospy.wait_for_service('/fcu_bridge_001/arm', timeout=15)
                assert rospy.get_param('/fcu_bridge_001/vendor_legacy_command_ack') is True
                subscribers = master.getSystemState('/pi_takeoff_test')[2][1]
                assert not any('/fcu_bridge_001' in nodes for _, nodes in subscribers), (
                    'takeoff mode must not subscribe to generic motion/mission/command topics')
                arm = rospy.ServiceProxy('/fcu_bridge_001/arm', Trigger)
                takeoff = rospy.ServiceProxy('/fcu_bridge_001/takeoff', Trigger)
                land = rospy.ServiceProxy('/fcu_bridge_001/land', Trigger)
                disarm = rospy.ServiceProxy('/fcu_bridge_001/disarm', Trigger)

                assert not arm().success, 'arm must reject a missing serial link'
                assert not takeoff().success, 'takeoff must reject a missing serial link'

                master_fd, slave_fd = pty.openpty()
                os.symlink(os.ttyname(slave_fd), port)
                os.set_blocking(master_fd, False)
                os.close(slave_fd)
                time.sleep(1.2)
                assert not takeoff().success, 'takeoff must require an arm request'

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
                        header_length = 10 if v2 else 6
                        if len(pending) < header_length:
                            break
                        length = header_length + pending[1] + 2
                        if v2 and pending[2] & 1:
                            length += 13
                        if len(pending) < length:
                            break
                        message_id = int.from_bytes(pending[7:10], 'little') if v2 else pending[5]
                        payload = bytes(pending[header_length:header_length + pending[1]])
                        sender = pending[5] if v2 else pending[3]
                        frames.append((message_id, payload, sender))
                        del pending[:length]
                    return frames

                def wait_for(predicate, label):
                    deadline = time.monotonic() + 3
                    while time.monotonic() < deadline:
                        for item in read_frames():
                            if predicate(item):
                                return item
                        time.sleep(.02)
                    raise AssertionError('missing MAVLink ' + label)

                packet = heartbeat_frame()
                saw_safe_heartbeat = False
                for _ in range(20):
                    os.write(master_fd, packet)
                    time.sleep(.1)
                    for message_id, payload, sender in read_frames():
                        if message_id == 0:
                            assert sender == 253
                            assert payload[4] == 18 and payload[6] == 0
                            saw_safe_heartbeat = True
                assert saw_safe_heartbeat, 'control launch must keep a passive heartbeat'

                assert not takeoff().success, 'takeoff must require an arm request after heartbeat'
                assert arm().success, 'arm frame should queue after a fresh FC heartbeat'
                arm_frame = wait_for(lambda f: f[0] == 11, 'arm SET_MODE')
                assert arm_frame[2] == 253
                assert arm_frame[1][4:6] == bytes([1, 220]), 'wrong arm target or mode'

                assert takeoff().success, 'takeoff should queue after explicit arm request'
                takeoff_frame = wait_for(
                    lambda f: f[0] == 76 and struct.unpack_from('<H', f[1], 28)[0] == 22,
                    'takeoff COMMAND_LONG')
                assert takeoff_frame[2] == 253
                assert takeoff_frame[1][30:32] == bytes([1, 1]), 'wrong takeoff target'
                os.write(master_fd, command_ack_frame(22, 1))
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    if any('VENDOR_ACK_OK (execution not confirmed)' in message
                           for message in ros_messages):
                        break
                    time.sleep(.05)
                else:
                    raise AssertionError('vendor ACK 1 was not labelled OK; recent ROS logs: '
                                         + repr(ros_messages[-8:]))
                assert not takeoff().success, 'one arm request must not permit two takeoffs'

                assert land().success
                land_frame = wait_for(
                    lambda f: f[0] == 76 and struct.unpack_from('<H', f[1], 28)[0] == 21,
                    'land COMMAND_LONG')
                assert land_frame[1][30:32] == bytes([1, 1])
                assert disarm().success
                disarm_frame = wait_for(lambda f: f[0] == 11, 'disarm SET_MODE')
                assert disarm_frame[1][4:6] == bytes([1, 92])

                print('PASS: no-link rejection, explicit arm gate, Pi sender/FC target IDs, '
                      'arm/takeoff/land/disarm frames, duplicate takeoff rejection')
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
