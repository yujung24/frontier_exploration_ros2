#!/usr/bin/env python3
"""Save before/after SLAM grids for a few reached observation goals."""
import math
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformException, TransformListener


def grid(msg):
    p = msg.info.origin
    return np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width), (
        p.position.x, p.position.y, msg.info.resolution, 2 * math.atan2(p.orientation.z, p.orientation.w)
    )


class Observer(Node):
    def __init__(self):
        super().__init__("observation_example_recorder")
        self.map = None
        self.pending = None
        self.saved = 0
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(OccupancyGrid, "/map", self.updated_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseStamped, "/explore/selected_frontier", self.selected, 10)

    def selected(self, msg):
        if self.saved >= 4 or self.map is None:
            return
        p = msg.pose
        target = (p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))
        if self.pending is None or math.dist(target[:2], self.pending[0][:2]) > 0.08:
            self.pending = (target, self.map, self.get_clock().now().nanoseconds)

    def updated_map(self, msg):
        self.map = msg
        if self.pending is None:
            return
        target, before, start = self.pending
        now = self.get_clock().now().nanoseconds
        if now <= start:
            return
        try:
            pose = self.buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except TransformException:
            return
        p = pose.transform.translation
        if math.dist(target[:2], (p.x, p.y)) > 0.22:
            return
        old, old_geometry = grid(before)
        new, new_geometry = grid(msg)
        self.saved += 1
        np.savez_compressed(f"observation_target_{self.saved}.npz",
                            target=target, before=old, before_geometry=old_geometry, after=new,
                            after_geometry=new_geometry, elapsed_sim_s=(now - start) / 1e9)
        self.pending = None


rclpy.init()
node = Observer()
try:
    while rclpy.ok() and not Path("finished").exists() and node.saved < 4:
        rclpy.spin_once(node, timeout_sec=0.25)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
