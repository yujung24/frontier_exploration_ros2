#!/usr/bin/env python3
"""Sample ground-truth-map clearance on the Gazebo odometry trajectory."""
import argparse
import csv
import math
import sys
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.ndimage import distance_transform_edt
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from coverage_monitor import parse_pgm


class Recorder(Node):
    def __init__(self, reference, writer):
        super().__init__("clearance_recorder")
        metadata = yaml.safe_load(reference.read_text())
        self.resolution = metadata["resolution"]
        self.x, self.y, yaw = metadata["origin"]
        if yaw or metadata["negate"]:
            raise ValueError("Clearance recording requires an axis-aligned non-negated reference map")
        pixels = parse_pgm(reference.parent / metadata["image"])[::-1]
        occupied = (255 - pixels) / 255 >= metadata["occupied_thresh"]
        self.clearance = distance_transform_edt(~occupied) * self.resolution
        self.writer = writer
        self.create_subscription(Odometry, "/odom", self.sample, qos_profile_sensor_data)
        self.create_timer(.05, self.mark_start)

    def mark_start(self):
        if Path("exploration_started").exists() and not Path("exploration_start_ros").exists():
            Path("exploration_start_ros").write_text(str(self.get_clock().now().nanoseconds / 1e9))

    def sample(self, msg):
        point = msg.pose.pose.position
        x = math.floor((point.x - self.x) / self.resolution)
        y = math.floor((point.y - self.y) / self.resolution)
        height, width = self.clearance.shape
        if 0 <= x < width and 0 <= y < height:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            q = msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
            self.writer.writerow([stamp, point.x, point.y, self.clearance[y, x] - .10, yaw])


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("reference", type=Path)
args, ros_args = parser.parse_known_args()
rclpy.init(args=ros_args)
with open("clearance_trace.csv", "w", buffering=1, newline="") as stream:
    writer = csv.writer(stream)
    writer.writerow(["sim_s", "odom_x_m", "odom_y_m", "clearance_m", "yaw_rad"])
    node = Recorder(args.reference, writer)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
