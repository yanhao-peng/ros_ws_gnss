#!/usr/bin/env python3
"""Read-only odometry scatter check while the aircraft remains stationary."""

import argparse
import json
import math
import statistics
import threading
import time

import rospy
from nav_msgs.msg import Odometry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=30.0)
    parser.add_argument('--topic', default='/odom_global_001')
    args = parser.parse_args(rospy.myargv()[1:])
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('duration must be positive and finite')

    rospy.init_node('check_stationary_odom', anonymous=True)
    samples = []
    lock = threading.Lock()

    def record(message):
        point = message.pose.pose.position
        if all(math.isfinite(value) for value in (point.x, point.y, point.z)):
            with lock:
                samples.append((time.monotonic(), point.x, point.y, point.z))

    rospy.Subscriber(args.topic, Odometry, record, queue_size=100)
    deadline = time.monotonic() + args.duration
    while time.monotonic() < deadline and not rospy.is_shutdown():
        time.sleep(max(0.0, min(.2, deadline - time.monotonic())))
    with lock:
        data = list(samples)
    if len(data) < 10:
        print(json.dumps({'status': 'insufficient_samples', 'count': len(data)}))
        return 1
    xs = [row[1] for row in data]
    ys = [row[2] for row in data]
    zs = [row[3] for row in data]
    mx, my = statistics.mean(xs), statistics.mean(ys)
    radii = sorted(math.hypot(x - mx, y - my) for x, y in zip(xs, ys))
    result = {
        'status': 'measured',
        'note': 'valid as stationary-position scatter only if the aircraft did not move',
        'topic': args.topic,
        'duration_s': round(data[-1][0] - data[0][0], 2),
        'samples': len(data),
        'xy_span_m': [round(max(xs) - min(xs), 3),
                      round(max(ys) - min(ys), 3)],
        'xy_radial_p95_m': round(radii[int(.95 * (len(radii) - 1))], 3),
        'z_span_m': round(max(zs) - min(zs), 3),
    }
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
