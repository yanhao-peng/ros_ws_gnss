#!/usr/bin/env python3
"""Inspect a serial link for MAVLink v1/v2 frames.

The default mode never writes to the device. ``--request-streams`` additionally
sends a GCS or explicitly selected onboard-controller heartbeat plus legacy
telemetry stream requests; it never sends arming, mode, mission, actuator, or
motion commands. The original terminal settings are restored on exit.
"""

import argparse
import collections
import os
import select
import struct
import termios
import time
import tty


MESSAGE_NAMES = {
    0: "HEARTBEAT",
    1: "SYS_STATUS",
    2: "SYSTEM_TIME",
    11: "SET_MODE",
    22: "PARAM_VALUE",
    24: "GPS_RAW_INT",
    26: "SCALED_IMU",
    27: "RAW_IMU",
    29: "SCALED_PRESSURE",
    30: "ATTITUDE",
    31: "ATTITUDE_QUATERNION",
    32: "LOCAL_POSITION_NED",
    33: "GLOBAL_POSITION_INT",
    65: "RC_CHANNELS",
    74: "VFR_HUD",
    76: "COMMAND_LONG",
    77: "COMMAND_ACK",
    101: "GLOBAL_VISION_POSITION_ESTIMATE",
    105: "HIGHRES_IMU",
    111: "TIMESYNC",
    147: "BATTERY_STATUS",
    230: "ESTIMATOR_STATUS",
    241: "VIBRATION",
    245: "EXTENDED_SYS_STATE",
}

BAUD_CONSTANTS = {
    rate: getattr(termios, "B{}".format(rate), None)
    for rate in (57600, 115200, 230400, 460800, 500000, 921600, 1000000, 1500000)
}

# The vendor firmware treats sysid 254 as a force-autonomy request. Use a
# different companion identity for a telemetry-only probe.
SOURCE_SYSTEM = 253
SOURCE_COMPONENT = 190


def x25_crc(data, extra):
    crc = 0xFFFF
    for value in data + bytes([extra]):
        tmp = value ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
    return crc


def mavlink1_frame(sequence, system_id, component_id, message_id, payload, crc_extra):
    header = struct.pack("<BBBBB", len(payload), sequence, system_id, component_id, message_id)
    return b"\xfe" + header + payload + struct.pack("<H", x25_crc(header + payload, crc_extra))


def telemetry_requests(sequence, target_system, target_component, profile):
    """Build bounded REQUEST_DATA_STREAM messages for sensor telemetry only."""
    if profile == "all":
        streams = ((0, 50),)
    elif profile == "raw":
        streams = ((1, 50),)
    else:
        # EXTENDED_STATUS, RC_CHANNELS, POSITION, EXTRA1/2/3, then RAW_SENSORS.
        # RAW_SENSORS stays last for older firmwares that retain only one request.
        streams = ((2, 5), (3, 5), (6, 10), (10, 10), (11, 10), (12, 5), (1, 50))
    frames = []
    for stream_id, rate_hz in streams:
        payload = struct.pack("<HBBBB", rate_hz, target_system, target_component, stream_id, 1)
        frames.append(mavlink1_frame(sequence, SOURCE_SYSTEM, SOURCE_COMPONENT, 66, payload, 148))
        sequence = (sequence + 1) & 0xFF
    return sequence, frames


def interval_requests(sequence, target_system, target_component):
    """Request IMU message periods with MAV_CMD_SET_MESSAGE_INTERVAL only."""
    frames = []
    for message_id in (26, 105, 31):
        payload = struct.pack(
            "<7fHBBB", float(message_id), 20000.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            511, target_system, target_component, 0
        )
        frames.append(mavlink1_frame(sequence, SOURCE_SYSTEM, SOURCE_COMPONENT, 76, payload, 152))
        sequence = (sequence + 1) & 0xFF
    return sequence, frames


def parameter_list_request(sequence, target_system, target_component):
    payload = struct.pack("<BB", target_system, target_component)
    frame = mavlink1_frame(
        sequence, SOURCE_SYSTEM, SOURCE_COMPONENT, 21, payload, 159
    )
    return (sequence + 1) & 0xFF, frame


def set_mode_frame(sequence, target_system, arm):
    # Mcontroller-v7 handles MAV_MODE_AUTO_ARMED/DISARMED through SET_MODE.
    base_mode = 220 if arm else 92
    payload = struct.pack("<IBB", 0, target_system, base_mode)
    frame = mavlink1_frame(
        sequence, SOURCE_SYSTEM, SOURCE_COMPONENT, 11, payload, 89
    )
    return (sequence + 1) & 0xFF, frame


def decode_param_value(payload):
    if len(payload) < 25:
        return None
    value, count, index = struct.unpack_from("<fHH", payload)
    param_id = payload[8:24].split(b"\0", 1)[0].decode("ascii", "replace")
    param_type = payload[24]
    return param_id, value, count, index, param_type


def extract_frames(buffer):
    """Return decoded frame headers and leave incomplete bytes in buffer."""
    frames = []
    while buffer:
        starts = [index for index in (buffer.find(b"\xfe"), buffer.find(b"\xfd")) if index >= 0]
        if not starts:
            buffer.clear()
            break
        start = min(starts)
        if start:
            del buffer[:start]
        if len(buffer) < 2:
            break

        payload_len = buffer[1]
        if buffer[0] == 0xFE:
            total = payload_len + 8
            if len(buffer) < total:
                break
            frames.append((1, buffer[3], buffer[4], buffer[5], bytes(buffer[6:6 + payload_len])))
        else:
            if len(buffer) < 10:
                break
            signed = bool(buffer[2] & 0x01)
            total = payload_len + 12 + (13 if signed else 0)
            if len(buffer) < total:
                break
            msgid = buffer[7] | (buffer[8] << 8) | (buffer[9] << 16)
            frames.append((2, buffer[5], buffer[6], msgid, bytes(buffer[10:10 + payload_len])))
        del buffer[:total]
    return frames


def summarize_payload(msgid, payload):
    try:
        if msgid == 0 and len(payload) >= 9:
            custom_mode, vehicle_type, autopilot, base_mode, system_status, version = struct.unpack_from(
                "<IBBBBB", payload
            )
            return "type={} autopilot={} base_mode=0x{:02x} status={} mavlink={}".format(
                vehicle_type, autopilot, base_mode, system_status, version
            )
        if msgid == 24 and len(payload) >= 30:
            lat, lon, alt = struct.unpack_from("<iii", payload, 8)
            fix_type = payload[28]
            satellites = payload[29]
            return "fix={} sats={} lat={:.7f} lon={:.7f} alt={:.3f}m".format(
                fix_type, satellites, lat / 1e7, lon / 1e7, alt / 1000.0
            )
        if msgid == 1 and len(payload) >= 31:
            present, enabled, healthy = struct.unpack_from("<III", payload)
            voltage_mv, current_ca = struct.unpack_from("<Hh", payload, 14)
            remaining = struct.unpack_from("<b", payload, 30)[0]
            return "sensors=0x{:08x}/0x{:08x}/0x{:08x} battery={:.3f}V {:.2f}A {}%".format(
                present, enabled, healthy, voltage_mv / 1000.0, current_ca / 100.0, remaining
            )
        if msgid == 26 and len(payload) >= 22:
            values = struct.unpack_from("<I9h", payload)
            return "accel=({},{},{}) gyro=({},{},{})".format(*values[1:7])
        if msgid == 30 and len(payload) >= 28:
            values = struct.unpack_from("<I6f", payload)
            return "rpy=({:.3f},{:.3f},{:.3f})rad".format(*values[1:4])
        if msgid == 31 and len(payload) >= 32:
            values = struct.unpack_from("<I7f", payload)
            return "q=({:.4f},{:.4f},{:.4f},{:.4f})".format(*values[1:5])
        if msgid == 33 and len(payload) >= 28:
            values = struct.unpack_from("<IiiiihhhH", payload)
            return "lat={:.7f} lon={:.7f} alt={:.3f}m rel={:.3f}m".format(
                values[1] / 1e7, values[2] / 1e7, values[3] / 1000.0, values[4] / 1000.0
            )
        if msgid == 76 and len(payload) >= 33:
            values = struct.unpack_from("<7fHBBB", payload)
            return "command={} target={}/{} params=({})".format(
                values[7], values[8], values[9],
                ",".join("{:.3g}".format(value) for value in values[:7])
            )
        if msgid == 77 and len(payload) >= 3:
            command, result = struct.unpack_from("<HB", payload)
            return "command={} result={}".format(command, result)
        if msgid == 147 and len(payload) >= 36:
            current_consumed, energy_consumed, temperature = struct.unpack_from("<iih", payload)
            voltages = struct.unpack_from("<10H", payload, 10)
            current_ca = struct.unpack_from("<h", payload, 30)[0]
            remaining = struct.unpack_from("<b", payload, 35)[0]
            shown = [value for value in voltages if value not in (0, 0xFFFF)]
            return "voltages_mV={} current={:.2f}A remaining={}% consumed={}mAh temp={}".format(
                shown, current_ca / 100.0, remaining, current_consumed,
                "unknown" if temperature == 0x7FFF else "{:.2f}C".format(temperature / 100.0)
            )
        if msgid == 101 and len(payload) >= 32:
            values = struct.unpack_from("<Q6f", payload)
            return "xyz=({:.3f},{:.3f},{:.3f}) rpy=({:.3f},{:.3f},{:.3f})".format(*values[1:7])
        if msgid == 105 and len(payload) >= 62:
            values = struct.unpack_from("<Q13fH", payload)
            return "accel=({:.3f},{:.3f},{:.3f}) gyro=({:.3f},{:.3f},{:.3f})".format(*values[1:7])
    except (IndexError, struct.error):
        pass
    return ""


def probe(device, baud, duration, request_streams, request_parameters,
          stream_profile, heartbeat_type, target_system, target_component,
          requested_action):
    baud_constant = BAUD_CONSTANTS.get(baud)
    if baud_constant is None:
        raise SystemExit("unsupported baud rate: {}".format(baud))

    active = request_streams or request_parameters or requested_action is not None
    access = os.O_RDWR if active else os.O_RDONLY
    fd = os.open(device, access | os.O_NOCTTY | os.O_NONBLOCK)
    original = termios.tcgetattr(fd)
    counts = collections.Counter()
    endpoints = collections.Counter()
    samples = {}
    parameters = {}
    vendor_parameters = {}
    raw_bytes = 0
    parsed_frames = 0
    buffer = bytearray()
    started = time.monotonic()
    sequence = 0
    last_heartbeat = -10.0
    requests_sent = False
    raw_retry_sent = False
    action_sent = False
    action_confirmed = False
    failsafe_disarm_sent = False
    flight_heartbeat_received = False
    last_armed_state = None
    try:
        tty.setraw(fd, termios.TCSANOW)
        attrs = termios.tcgetattr(fd)
        attrs[4] = baud_constant
        attrs[5] = baud_constant
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIFLUSH)

        while time.monotonic() - started < duration:
            elapsed = time.monotonic() - started
            if active and elapsed - last_heartbeat >= 1.0:
                vehicle_type = 18 if heartbeat_type == "onboard" or requested_action else 6
                heartbeat = struct.pack("<IBBBBB", 0, vehicle_type, 8, 64, 4, 3)
                os.write(fd, mavlink1_frame(sequence, SOURCE_SYSTEM, SOURCE_COMPONENT, 0, heartbeat, 50))
                sequence = (sequence + 1) & 0xFF
                last_heartbeat = elapsed
            if request_streams and not requests_sent and elapsed >= 0.5:
                sequence, frames = telemetry_requests(
                    sequence, target_system, target_component, stream_profile
                )
                for frame in frames:
                    os.write(fd, frame)
                sequence, frames = interval_requests(sequence, target_system, target_component)
                for frame in frames:
                    os.write(fd, frame)
                requests_sent = True
            if request_parameters and not requests_sent and elapsed >= 0.5:
                sequence, frame = parameter_list_request(
                    sequence, target_system, target_component
                )
                os.write(fd, frame)
                requests_sent = True
            if request_streams and requests_sent and not raw_retry_sent and elapsed >= 3.5:
                retry_stream = 0 if stream_profile == "all" else 1
                payload = struct.pack(
                    "<HBBBB", 50, target_system, target_component, retry_stream, 1
                )
                os.write(fd, mavlink1_frame(
                    sequence, SOURCE_SYSTEM, SOURCE_COMPONENT, 66, payload, 148
                ))
                sequence = (sequence + 1) & 0xFF
                raw_retry_sent = True
            if requested_action and flight_heartbeat_received and not action_sent:
                requested_armed = requested_action == "arm"
                if last_armed_state == requested_armed:
                    action_confirmed = True
                    action_sent = True
                else:
                    sequence, frame = set_mode_frame(
                        sequence, target_system, requested_armed
                    )
                    os.write(fd, frame)
                    action_sent = True
            ready, _, _ = select.select([fd], [], [], 0.25)
            if not ready:
                continue
            chunk = os.read(fd, 65536)
            raw_bytes += len(chunk)
            buffer.extend(chunk)
            for version, sysid, compid, msgid, payload in extract_frames(buffer):
                parsed_frames += 1
                counts[msgid] += 1
                endpoints[(version, sysid, compid)] += 1
                samples.setdefault(msgid, summarize_payload(msgid, payload))
                if msgid == 0 and sysid == target_system and len(payload) >= 9:
                    flight_heartbeat_received = True
                    last_armed_state = bool(payload[6] & 0x80)
                    if requested_action:
                        action_confirmed = last_armed_state == (requested_action == "arm")
                if msgid == 22:
                    decoded = decode_param_value(payload)
                    if decoded:
                        parameters[decoded[0]] = decoded[1:]
                if msgid == 76 and sysid == target_system and len(payload) >= 33:
                    values = struct.unpack_from('<7fHBBB', payload)
                    if values[7] == 180 and values[0].is_integer():
                        vendor_parameters[int(values[0])] = values[1]
    finally:
        if requested_action == "arm" and action_sent and not action_confirmed:
            # If an arm frame was transmitted but the FC never reported an armed
            # state, explicitly return it to the locked state before closing.
            try:
                sequence, frame = set_mode_frame(sequence, target_system, False)
                os.write(fd, frame)
                time.sleep(0.1)
                os.write(fd, frame)
                failsafe_disarm_sent = True
            except OSError:
                pass
        termios.tcsetattr(fd, termios.TCSANOW, original)
        os.close(fd)

    elapsed = time.monotonic() - started
    print("device={} baud={} duration={:.1f}s bytes={} frames={} frame_rate={:.1f}Hz".format(
        device, baud, elapsed, raw_bytes, parsed_frames, parsed_frames / elapsed if elapsed else 0.0
    ))
    if endpoints:
        print("endpoints:")
        for (version, sysid, compid), count in endpoints.most_common():
            print("  MAVLink{} sysid={} compid={}: {} frames".format(version, sysid, compid, count))
    if counts:
        print("messages:")
        for msgid, count in counts.most_common():
            name = MESSAGE_NAMES.get(msgid, "UNKNOWN")
            sample = samples.get(msgid, "")
            suffix = " sample=" + sample if sample else ""
            print("  {:>6} {:<34} {:>6}{}".format(msgid, name, count, suffix))
    if parameters:
        print("parameters:")
        for param_id in sorted(parameters):
            value, count, index, param_type = parameters[param_id]
            print("  {}={} index={}/{} type={}".format(
                param_id, value, index, count, param_type
            ))
    if vendor_parameters:
        print("vendor numeric parameters (read-only reply):")
        for index in sorted(vendor_parameters):
            print("  {}={}".format(index, vendor_parameters[index]))
        if 20 in vendor_parameters:
            print("  pilot_takeoff_alt={} cm (vendor parameter 20)".format(
                vendor_parameters[20]))
    if requested_action:
        desired = requested_action.upper()
        if action_confirmed:
            print("{} CONFIRMED: heartbeat safety_armed={}".format(
                desired, "true" if last_armed_state else "false"
            ))
        else:
            if requested_action == "arm":
                if failsafe_disarm_sent:
                    print("ARM NOT CONFIRMED; FAIL-SAFE DISARM SENT")
                elif not action_sent:
                    print("ARM NOT SENT: no flight-controller heartbeat")
                else:
                    print("ARM NOT CONFIRMED; FAIL-SAFE DISARM COULD NOT BE SENT")
            else:
                print("DISARM NOT CONFIRMED")
            return 3
    return 0 if parsed_frames else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/serial0")
    parser.add_argument("--baud", type=int, default=460800, choices=sorted(BAUD_CONSTANTS))
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument("--request-streams", action="store_true",
                        help="send only GCS heartbeat and sensor telemetry requests")
    parser.add_argument("--request-parameters", action="store_true",
                        help="send a read-only MAVLink parameter-list request")
    parser.add_argument("--stream-profile", choices=("standard", "raw", "all"),
                        default="standard")
    parser.add_argument("--heartbeat-type", choices=("gcs", "onboard"), default="gcs",
                        help="MAVLink identity; onboard enables IMU on Mcontroller GPIO UART")
    parser.add_argument("--target-system", type=int, default=1)
    parser.add_argument("--target-component", type=int, default=1)
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--arm", action="store_true",
                        help="send Mcontroller SET_MODE arm after a flight-controller heartbeat")
    action.add_argument("--disarm", action="store_true",
                        help="send Mcontroller SET_MODE disarm after a flight-controller heartbeat")
    parser.add_argument("--confirm-props-removed", action="store_true",
                        help="required explicit guard for --arm")
    args = parser.parse_args()
    if args.arm and not args.confirm_props_removed:
        parser.error("--arm requires --confirm-props-removed")
    requested_action = "arm" if args.arm else "disarm" if args.disarm else None
    raise SystemExit(probe(args.device, args.baud, args.duration, args.request_streams,
                           args.request_parameters, args.stream_profile, args.heartbeat_type,
                           args.target_system, args.target_component, requested_action))


if __name__ == "__main__":
    main()
