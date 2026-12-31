#!/usr/bin/env python3
"""Writes the robot speed and the simulated time in speed.csv, to plot the load against the motion.

Same file and same columns as the one the map keeper writes during mapping, so plot_run.py reads both
the same way: speed (m/s), yaw rate (rad/s) and the simulated time taken from the odometry header,
from which the plot computes the simulator's real-time factor. One line every 0.5 s at most.
It does nothing else: no ROS output, no map, almost no load.

    ros2 run evr_bringup speed_logger --ros-args -p out_dir:=~/evr_runs/navigation_x -p odom_topic:=/odom
"""
import csv
import math
import os
import time
from datetime import datetime

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

SPEED_LOG_PERIOD_S = 0.5


class SpeedLogger(Node):
    def __init__(self):
        super().__init__("speed_logger")
        self.declare_parameter("out_dir", os.path.expanduser("~/evr_runs/run"))
        self.declare_parameter("odom_topic", "/odom")
        out_dir = os.path.expanduser(self.get_parameter("out_dir").value)
        os.makedirs(out_dir, exist_ok=True)
        self._f = open(os.path.join(out_dir, "speed.csv"), "w", newline="")
        self._w = csv.writer(self._f)
        self._w.writerow(["t_epoch", "time_iso", "speed_mps", "yaw_rate_rps", "sim_time_s"])
        self._last = 0.0
        topic = self.get_parameter("odom_topic").value
        self.create_subscription(Odometry, topic, self._on_odom, qos_profile_sensor_data)
        self.get_logger().info(f"Writing the speed of {topic} in {out_dir}/speed.csv")

    def _on_odom(self, msg):
        now = time.time()
        if now - self._last < SPEED_LOG_PERIOD_S:
            return
        self._last = now
        v = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self._w.writerow([round(now, 3), datetime.fromtimestamp(now).isoformat(timespec="seconds"),
                          round(v, 3), round(msg.twist.twist.angular.z, 3),
                          round(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, 3)])
        self._f.flush()

    def close(self):
        self._f.close()


def main():
    rclpy.init()
    node = SpeedLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
