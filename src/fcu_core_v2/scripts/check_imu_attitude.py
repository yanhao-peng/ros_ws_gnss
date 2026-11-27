#!/usr/bin/env python3
"""Read-only display of IMU attitude angles and quaternion validity."""
import argparse
import math
import threading
import time

import rospy
from sensor_msgs.msg import Imu


def describe(msg):
    if msg.orientation_covariance[0] == -1:
        return '姿态不可用：等待有效姿态消息，或消息已过期'
    q = msg.orientation
    norm = math.hypot(q.w, q.x, q.y, q.z)
    if not math.isfinite(norm) or norm < 1e-6:
        return '姿态无效：四元数不是有效旋转'
    w, x, y, z = q.w/norm, q.x/norm, q.y/norm, q.z/norm
    roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    pitch = math.asin(max(-1., min(1., 2*(w*y-z*x))))
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    values = [math.degrees(angle) for angle in (roll, pitch, yaw)]
    return ('横滚={:+7.2f}°  俯仰={:+7.2f}°  偏航={:+7.2f}°  '
            '四元数模长={:.9f}  frame={}').format(*values, norm, msg.header.frame_id)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/imu_global_001')
    parser.add_argument('--duration', type=float, help='Seconds to observe; default runs until Ctrl+C')
    args = parser.parse_args(rospy.myargv()[1:])
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error('--duration must be a positive number')
    rospy.init_node('check_imu_attitude', anonymous=True)
    lock = threading.Lock()
    latest = None
    received_at = 0.

    def receive(msg):
        nonlocal latest, received_at
        with lock:
            latest, received_at = msg, time.monotonic()

    sub = rospy.Subscriber(args.topic, Imu, receive, queue_size=1)
    start = time.monotonic()
    print('显示 FLU/NWU 姿态角，正方向按右手定则；偏航以飞控参考方向为准。', flush=True)
    try:
        while not rospy.is_shutdown() and (args.duration is None or time.monotonic()-start < args.duration):
            with lock:
                msg, age = latest, time.monotonic()-received_at
            if msg is None:
                output = '等待 IMU 数据：' + args.topic
            elif age > 1.:
                output = 'IMU 接收已中断（距上一帧 {:.1f} 秒）'.format(age)
            else:
                output = describe(msg)
            print(output, flush=True)
            time.sleep(.5)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
