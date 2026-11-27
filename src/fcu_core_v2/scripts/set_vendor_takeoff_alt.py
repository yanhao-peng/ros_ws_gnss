#!/usr/bin/env python3
"""One-shot Mcontroller takeoff-height update with pre-read and read-back.

This changes the controller's persistent vendor parameter 20. It never sends
arm, takeoff, land, position, or actuator commands. Only run with the aircraft
on the ground and the ROS serial owner stopped.
"""

import argparse
import json
import math
import os
import select
import struct
import termios
import time
import tty

from probe_mavlink_serial import (BAUD_CONSTANTS, SOURCE_COMPONENT,
                                  SOURCE_SYSTEM, extract_frames,
                                  mavlink1_frame, parameter_list_request)


PARAMETER_NUMBER = 20
COMMAND_DO_SET_PARAMETER = 180


def parameter_update_frame(sequence, target_system, target_component, value_cm):
    payload = struct.pack('<7fHBBB',
                          float(PARAMETER_NUMBER), float(value_cm),
                          0.0, 0.0, 0.0, 0.0, 0.0,
                          COMMAND_DO_SET_PARAMETER,
                          target_system, target_component, 0)
    return ((sequence + 1) & 0xff,
            mavlink1_frame(sequence, SOURCE_SYSTEM, SOURCE_COMPONENT,
                           76, payload, 152))


def heartbeat_frame(sequence):
    payload = struct.pack('<IBBBBB', 0, 18, 8, 64, 4, 3)
    return ((sequence + 1) & 0xff,
            mavlink1_frame(sequence, SOURCE_SYSTEM, SOURCE_COMPONENT,
                           0, payload, 50))


def read_vendor_parameter_20(payload):
    if len(payload) < 33:
        return None
    values = struct.unpack_from('<7fHBBB', payload)
    if values[7] != COMMAND_DO_SET_PARAMETER or values[0] != PARAMETER_NUMBER:
        return None
    return values[1]


def update(device, baud, target_system, target_component,
           expected_current_cm, new_cm, timeout):
    fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    original = termios.tcgetattr(fd)
    sequence = 0
    buffer = bytearray()
    stage = 'await_heartbeat'
    observed_old = None
    observed_echo = None
    deadline = time.monotonic() + timeout
    last_heartbeat = 0.0
    write_count = 0
    try:
        tty.setraw(fd, termios.TCSANOW)
        attrs = termios.tcgetattr(fd)
        attrs[4] = BAUD_CONSTANTS[baud]
        attrs[5] = BAUD_CONSTANTS[baud]
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIFLUSH)
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now - last_heartbeat >= 1.0:
                sequence, frame = heartbeat_frame(sequence)
                os.write(fd, frame)
                last_heartbeat = now
            ready, _, _ = select.select([fd], [], [], 0.2)
            if not ready:
                continue
            buffer.extend(os.read(fd, 65536))
            for _version, sysid, compid, msgid, payload in extract_frames(buffer):
                if sysid != target_system or compid != target_component:
                    continue
                if msgid == 0 and stage == 'await_heartbeat':
                    sequence, frame = parameter_list_request(
                        sequence, target_system, target_component)
                    os.write(fd, frame)
                    stage = 'await_original'
                if msgid != 76:
                    continue
                value = read_vendor_parameter_20(payload)
                if value is None:
                    continue
                if stage == 'await_original':
                    observed_old = value
                    if not math.isclose(value, expected_current_cm, abs_tol=0.01):
                        raise RuntimeError(
                            'parameter 20 changed: observed {:.2f} cm, expected {:.2f} cm; no write sent'
                            .format(value, expected_current_cm))
                    sequence, frame = parameter_update_frame(
                        sequence, target_system, target_component, new_cm)
                    os.write(fd, frame)
                    write_count += 1
                    stage = 'await_echo'
                elif stage == 'await_echo' and math.isclose(
                        value, new_cm, abs_tol=0.01):
                    observed_echo = value
                    sequence, frame = parameter_list_request(
                        sequence, target_system, target_component)
                    os.write(fd, frame)
                    stage = 'await_readback'
                elif stage == 'await_readback':
                    if not math.isclose(value, new_cm, abs_tol=0.01):
                        raise RuntimeError(
                            'read-back mismatch: {:.2f} cm after write'.format(value))
                    return dict(status='verified', old_cm=observed_old,
                                new_cm=value, echoed_cm=observed_echo,
                                writes=write_count)
        raise RuntimeError('timeout at {}; writes={}; old={}; echo={}'.format(
            stage, write_count, observed_old, observed_echo))
    finally:
        termios.tcsetattr(fd, termios.TCSANOW, original)
        os.close(fd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device', default='/dev/serial0')
    parser.add_argument('--baud', type=int, default=460800,
                        choices=sorted(BAUD_CONSTANTS))
    parser.add_argument('--target-system', type=int, default=1)
    parser.add_argument('--target-component', type=int, default=1)
    parser.add_argument('--expected-current-cm', type=float, required=True)
    parser.add_argument('--new-cm', type=float, required=True)
    parser.add_argument('--timeout', type=float, default=12.0)
    parser.add_argument('--confirm-persistent-write', action='store_true',
                        required=True)
    args = parser.parse_args()
    if (not math.isfinite(args.expected_current_cm) or
            not math.isfinite(args.new_cm) or
            not 30 <= args.new_cm <= 200 or
            not math.isfinite(args.timeout) or args.timeout <= 0 or
            not 1 <= args.target_system <= 255 or
            not 1 <= args.target_component <= 255):
        parser.error('invalid parameter, target, or timeout')
    try:
        result = update(args.device, args.baud, args.target_system,
                        args.target_component, args.expected_current_cm,
                        args.new_cm, args.timeout)
    except (OSError, RuntimeError) as error:
        print(json.dumps(dict(status='not_verified', reason=str(error))))
        return 1
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
