#!/usr/bin/env python3
"""Filter GNSS odometry for control and RViz visualization."""

import copy
import math
from collections import deque

import rospy
from nav_msgs.msg import Odometry


class GnssFilterNode:
    """Reject GNSS position outliers and publish a smoothed visualization."""

    def __init__(self):
        self.max_speed = float(rospy.get_param("~max_speed", 5.0))
        self.window_size = int(rospy.get_param("~window_size", 5))

        if not math.isfinite(self.max_speed) or self.max_speed <= 0.0:
            raise ValueError("~max_speed must be a finite value greater than zero")
        if self.window_size <= 0:
            raise ValueError("~window_size must be greater than zero")

        self.input_topic = rospy.get_param("~input_topic", "/odom_global_001")
        self.filtered_topic = rospy.get_param(
            "~filtered_topic", "/odom_global_filtered"
        )
        self.smooth_topic = rospy.get_param("~smooth_topic", "/odom_global_smooth")

        self.last_valid_position = None
        self.last_valid_stamp = None
        self.position_window = deque(maxlen=self.window_size)

        self.filtered_pub = rospy.Publisher(
            self.filtered_topic, Odometry, queue_size=10
        )
        self.smooth_pub = rospy.Publisher(
            self.smooth_topic, Odometry, queue_size=10
        )
        self.odom_sub = rospy.Subscriber(
            self.input_topic, Odometry, self.odom_callback, queue_size=50
        )

        rospy.loginfo(
            "gnss_filter started: input=%s, filtered=%s, smooth=%s, "
            "max_speed=%.3f m/s, window_size=%d",
            self.input_topic,
            self.filtered_topic,
            self.smooth_topic,
            self.max_speed,
            self.window_size,
        )

    @staticmethod
    def _position_tuple(msg):
        position = msg.pose.pose.position
        return position.x, position.y, position.z

    @staticmethod
    def _is_finite_position(position):
        return all(math.isfinite(value) for value in position)

    def _is_valid_measurement(self, position, stamp):
        """Return True when the current position can become the new valid point."""
        if not self._is_finite_position(position):
            rospy.logwarn_throttle(1.0, "GNSS point rejected: non-finite position")
            return False

        if self.last_valid_position is None:
            return True

        dt = (stamp - self.last_valid_stamp).to_sec()
        if not math.isfinite(dt) or dt <= 0.0:
            rospy.logwarn_throttle(
                1.0,
                "GNSS point rejected: timestamp did not advance (dt=%.6f s)",
                dt,
            )
            return False

        dx = position[0] - self.last_valid_position[0]
        dy = position[1] - self.last_valid_position[1]
        dz = position[2] - self.last_valid_position[2]
        distance = math.sqrt(dx * dx + dy * dy + dz * dz)
        speed = distance / dt

        if speed > self.max_speed:
            rospy.logwarn_throttle(
                1.0,
                "GNSS outlier rejected: speed=%.3f m/s exceeds %.3f m/s",
                speed,
                self.max_speed,
            )
            return False

        return True

    @staticmethod
    def _set_position(msg, position):
        msg.pose.pose.position.x = position[0]
        msg.pose.pose.position.y = position[1]
        msg.pose.pose.position.z = position[2]

    def odom_callback(self, msg):
        current_position = self._position_tuple(msg)

        if self._is_valid_measurement(current_position, msg.header.stamp):
            self.last_valid_position = current_position
            self.last_valid_stamp = msg.header.stamp
        elif self.last_valid_position is None:
            # There is no valid position available to hold yet.
            return

        # Control output: preserve the complete current Odometry message and only
        # replace an invalid position with the last accepted GNSS position.
        filtered_msg = copy.deepcopy(msg)
        self._set_position(filtered_msg, self.last_valid_position)
        self.filtered_pub.publish(filtered_msg)

        # RViz output: smooth only x/y/z after outlier rejection. All other fields
        # (stamp, frame IDs, orientation, covariance and twist) remain current.
        self.position_window.append(self.last_valid_position)
        sample_count = float(len(self.position_window))
        mean_position = tuple(
            sum(position[axis] for position in self.position_window) / sample_count
            for axis in range(3)
        )

        smooth_msg = copy.deepcopy(filtered_msg)
        self._set_position(smooth_msg, mean_position)
        self.smooth_pub.publish(smooth_msg)


def main():
    rospy.init_node("gnss_filter_node")
    try:
        GnssFilterNode()
    except (TypeError, ValueError) as exc:
        rospy.logfatal("Invalid gnss_filter configuration: %s", exc)
        return
    rospy.spin()


if __name__ == "__main__":
    main()
