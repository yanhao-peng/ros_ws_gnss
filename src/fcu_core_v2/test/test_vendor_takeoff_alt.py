#!/usr/bin/env python3
"""Pseudo-terminal tests; no flight controller or ROS connection."""

import importlib.util
import os
import pty
import select
import struct
import threading
import time
from pathlib import Path
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
import sys
sys.path.insert(0, str(SCRIPTS))
SPEC = importlib.util.spec_from_file_location(
    'set_vendor_takeoff_alt', SCRIPTS / 'set_vendor_takeoff_alt.py')
UPDATE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(UPDATE)


class FakeController:
    def __init__(self, altitude_cm):
        self.master, self.slave = pty.openpty()
        self.device = os.ttyname(self.slave)
        self.altitude_cm = altitude_cm
        self.writes = []
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, _kind, _value, _traceback):
        self.stop.set()
        self.thread.join(timeout=2)
        os.close(self.master)
        os.close(self.slave)

    def send(self, message_id, payload, crc_extra):
        frame = UPDATE.mavlink1_frame(0, 1, 1, message_id, payload, crc_extra)
        os.write(self.master, frame)

    def run(self):
        pending = bytearray()
        heartbeat = struct.pack('<IBBBBB', 0, 1, 0, 0, 3, 3)
        last_heartbeat = 0.0
        while not self.stop.is_set():
            if time.monotonic() - last_heartbeat >= .2:
                self.send(0, heartbeat, 50)
                last_heartbeat = time.monotonic()
            ready, _, _ = select.select([self.master], [], [], .05)
            if not ready:
                continue
            try:
                pending.extend(os.read(self.master, 4096))
            except OSError:
                continue
            for _version, _sysid, _compid, message_id, payload in UPDATE.extract_frames(pending):
                if message_id == 21:
                    answer = struct.pack('<7fHBBB', 20.0, self.altitude_cm,
                                         0, 0, 0, 0, 0, 180, 0, 0, 0)
                    self.send(76, answer, 152)
                elif message_id == 76:
                    values = struct.unpack_from('<7fHBBB', payload)
                    self.writes.append(values)
                    if values[7] == 180 and values[0] == 20.0:
                        self.altitude_cm = values[1]
                        answer = struct.pack('<7fHBBB', 20.0, self.altitude_cm,
                                             0, 0, 0, 0, 0, 180, 0, 0, 0)
                        self.send(76, answer, 152)


class VendorParameterTest(unittest.TestCase):
    def test_updates_once_and_reads_back(self):
        with FakeController(60.0) as controller:
            result = UPDATE.update(controller.device, 460800, 1, 1,
                                   60.0, 100.0, 4.0)
            self.assertEqual(result['status'], 'verified')
            self.assertEqual(result['old_cm'], 60.0)
            self.assertEqual(result['new_cm'], 100.0)
            self.assertEqual(result['writes'], 1)
            self.assertEqual(len(controller.writes), 1)
            self.assertEqual(controller.writes[0][7:10], (180, 1, 1))

    def test_mismatch_never_writes(self):
        with FakeController(70.0) as controller:
            with self.assertRaisesRegex(RuntimeError, 'no write sent'):
                UPDATE.update(controller.device, 460800, 1, 1,
                              60.0, 100.0, 4.0)
            self.assertEqual(controller.writes, [])


if __name__ == '__main__':
    unittest.main()
