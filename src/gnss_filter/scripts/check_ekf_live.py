#!/usr/bin/env python3
"""Read-only acceptance check for the live IMU + position EKF topics."""

import argparse
import json
import math
import sys
import threading
import time

import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class LiveCheck:
    def __init__(self):
        self.lock = threading.Lock()
        self.status = None
        self.output_count = 0
        self.first_arrival = None
        self.last_arrival = None
        self.last_sensor_stamp = None
        self.non_monotonic_stamps = 0
        self.invalid_outputs = 0

    def receive_status(self, msg):
        try:
            value = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.status = value

    def receive_odom(self, msg):
        now = time.monotonic()
        stamp = msg.header.stamp.to_sec()
        position = msg.pose.pose.position
        velocity = msg.twist.twist.linear
        orientation = msg.pose.pose.orientation
        angular_velocity = msg.twist.twist.angular
        values = [
            stamp,
            position.x,
            position.y,
            position.z,
            velocity.x,
            velocity.y,
            velocity.z,
            msg.pose.covariance[0],
            msg.pose.covariance[7],
            msg.pose.covariance[14],
            msg.twist.covariance[0],
            msg.twist.covariance[7],
            msg.twist.covariance[14],
        ]
        extra_values = [orientation.x, orientation.y, orientation.z, orientation.w,
                        angular_velocity.x, angular_velocity.y, angular_velocity.z]
        extra_values += list(msg.pose.covariance) + list(msg.twist.covariance)
        quaternion_norm = math.sqrt(sum(value * value for value in extra_values[:4]))
        with self.lock:
            if self.last_sensor_stamp is not None and stamp <= self.last_sensor_stamp:
                self.non_monotonic_stamps += 1
            self.last_sensor_stamp = stamp
            if (not all(math.isfinite(value) for value in values + extra_values)
                    or abs(quaternion_norm - 1.0) > 1.0e-5 or any(
                value <= 0.0 for value in values[7:]
            )):
                self.invalid_outputs += 1
            self.output_count += 1
            if self.first_arrival is None:
                self.first_arrival = now
            self.last_arrival = now

    def snapshot(self):
        with self.lock:
            if (
                self.output_count > 1
                and self.last_arrival is not None
                and self.last_arrival > self.first_arrival
            ):
                rate = (self.output_count - 1) / (
                    self.last_arrival - self.first_arrival
                )
            else:
                rate = 0.0
            return {
                "status": dict(self.status) if self.status else None,
                "output_count": self.output_count,
                "output_rate_hz": rate,
                "non_monotonic_stamps": self.non_monotonic_stamps,
                "invalid_outputs": self.invalid_outputs,
            }


def evaluate(snapshot, minimum_rate, maximum_rejections, maximum_resets):
    failures = []
    status = snapshot["status"]
    if status is None:
        failures.append("没有收到 EKF 状态")
    elif status.get("mode") != "running":
        failures.append("EKF 最终状态不是 running")
    if snapshot["output_rate_hz"] < minimum_rate:
        failures.append(
            "输出频率 {:.1f} Hz 低于 {:.1f} Hz".format(
                snapshot["output_rate_hz"], minimum_rate
            )
        )
    if snapshot["non_monotonic_stamps"]:
        failures.append("发现非递增时间戳")
    if snapshot["invalid_outputs"]:
        failures.append("发现非有限状态或无效协方差")
    if status is not None and status.get("rejected_positions", 0) > maximum_rejections:
        failures.append("位置拒绝数超过限制")
    if status is not None and status.get("resets", 0) > maximum_resets:
        failures.append("EKF 重置数超过限制")
    if status is not None and status.get("model") == "inertial_eskf_15":
        if status.get("numerical_faults", 0):
            failures.append("ESKF 出现数值故障")
        if status.get("invalid_imu_messages", 0):
            failures.append("ESKF 收到无效 IMU 数据")
        norm = status.get("quaternion_norm", float("nan"))
        diagonal = status.get("covariance_diagonal", [])
        if not math.isfinite(norm) or abs(norm-1.0) > 1.0e-5:
            failures.append("ESKF 姿态四元数无效")
        if len(diagonal) != 15 or not all(math.isfinite(value) and value > 0. for value in diagonal):
            failures.append("ESKF 15 维状态协方差无效")
    return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=45.0)
    parser.add_argument("--odom-topic", default="/odom_global_ekf")
    parser.add_argument("--status-topic", default="/imu_position_ekf/status")
    parser.add_argument("--minimum-rate", type=float, default=150.0)
    parser.add_argument("--maximum-rejections", type=int, default=0)
    parser.add_argument("--maximum-resets", type=int, default=0)
    args = parser.parse_args(rospy.myargv()[1:])
    if not math.isfinite(args.duration) or args.duration <= 0.0:
        parser.error("--duration must be positive")

    rospy.init_node("check_ekf_live", anonymous=True)
    check = LiveCheck()
    rospy.Subscriber(args.odom_topic, Odometry, check.receive_odom, queue_size=400)
    rospy.Subscriber(args.status_topic, String, check.receive_status, queue_size=10)
    start = time.monotonic()
    print(
        "开始只读检查；飞机保持静止，等待 EKF 完成标定并输出。",
        flush=True,
    )
    try:
        while not rospy.is_shutdown() and time.monotonic() - start < args.duration:
            time.sleep(0.2)
    except KeyboardInterrupt:
        return 130

    snapshot = check.snapshot()
    failures = evaluate(
        snapshot,
        args.minimum_rate,
        args.maximum_rejections,
        args.maximum_resets,
    )
    print(json.dumps(snapshot, ensure_ascii=False, sort_keys=True, indent=2))
    if failures:
        print("地面检查未通过：" + "；".join(failures), file=sys.stderr)
        return 1
    print("地面检查通过：EKF 已运行，频率、时间戳、协方差和故障计数正常。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
