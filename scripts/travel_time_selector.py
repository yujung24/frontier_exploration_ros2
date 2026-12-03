#!/usr/bin/env python3

import math
import time
from types import SimpleNamespace

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseArray, PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from tf2_ros import Buffer, TransformException, TransformListener

from frontier_exploration_ros2.srv import ControlExploration
from travel_time.continuous_timing import (
    InvalidMotionState,
    InvalidTimingPath,
    connect_start,
    validate_motion_state,
)
from travel_time.continuous_timing_v3 import evaluate_path


TIME_COST = {"A": "time_distance_v3_s", "B": "time_turn_v3_s", "C": "time_accel_v3_s"}
ENDPOINT_TOLERANCE_M = 0.20


def yaw_of(q):
    length = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(length) or length == 0.0:
        return math.nan
    x, y, z, w = (value / length for value in (q.x, q.y, q.z, q.w))
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class TravelTimeSelector(Node):
    def __init__(self):
        super().__init__("travel_time_selector")
        self.frontier_list = None
        self.current_goal_active = False
        self.current_goal_handle = None
        self.goal_cancel_sent = False
        self.stopping = False
        self.grid = None
        self.odometry = None
        self.batch = None
        self.retry_at = 0.0
        self.last_diagnostic = ""

        strategy = self.declare_parameter("time_strategy", "C").value
        if strategy not in TIME_COST:
            raise ValueError("time_strategy must be A, B or C")
        self.cost_key = TIME_COST[strategy]
        self.allow_unknown = self.declare_parameter("timing_allow_unknown", False).value
        self.planner_id = self.declare_parameter("planner_id", "GridBased").value
        self.min_goal_distance = float(self.declare_parameter("frontier_selection_min_distance", 0.5).value)

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseArray, "/frontier_list", self.frontiers_callback, map_qos)
        self.create_subscription(OccupancyGrid, "/map", self.map_callback, map_qos)
        self.create_subscription(Odometry, "/odom", self.odometry_callback, qos_profile_sensor_data)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.planner = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.create_service(ControlExploration, "control_travel_time", self.stop_selection)
        self.selection_timer = self.create_timer(
            0.05,
            self.update_selection,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.get_logger().info(
            f"Travel-time selector active: use_sim_time={self.get_parameter('use_sim_time').value}, "
            f"strategy={strategy}, planner={self.planner_id}, selection_mode=travel_time"
        )

    def map_callback(self, msg):
        if msg.header.frame_id != "map":
            self.grid = None
            return
        info = msg.info
        self.grid = SimpleNamespace(
            width=info.width,
            height=info.height,
            resolution=info.resolution,
            data=tuple(msg.data),
            allow_unknown=self.allow_unknown,
            origin_x=info.origin.position.x,
            origin_y=info.origin.position.y,
            origin_yaw=yaw_of(info.origin.orientation),
        )

    def odometry_callback(self, msg):
        self.odometry = msg

    def get_robot_pose(self, body_frame):
        transform = self.tf_buffer.lookup_transform("map", body_frame, rclpy.time.Time())
        position = transform.transform.translation
        return position.x, position.y, yaw_of(transform.transform.rotation)

    def motion_snapshot(self):
        msg = self.odometry
        if msg is None:
            return None, "Odometry has not arrived on /odom"
        if msg.header.frame_id != "odom":
            return None, f"Odometry frame is '{msg.header.frame_id}', expected 'odom'"
        if msg.child_frame_id not in ("base_link", "base_footprint"):
            return None, f"Odometry child frame is '{msg.child_frame_id}'"
        try:
            x, y, yaw = self.get_robot_pose(msg.child_frame_id)
        except TransformException as exc:
            return None, f"map -> {msg.child_frame_id} TF unavailable: {exc}"
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular
        if not all(map(math.isfinite, (x, y, yaw, v.x, v.y, v.z, w.x, w.y, w.z))):
            return None, "Pose or odometry velocities are not finite"
        if math.hypot(v.y, v.z) > 0.01 or math.hypot(w.x, w.y) > 0.01:
            return None, "Odometry has lateral or out-of-plane motion"
        try:
            validate_motion_state(v.x, w.z)
        except InvalidMotionState as exc:
            return None, str(exc)
        return SimpleNamespace(xy=(x, y), yaw=yaw, v=v.x, w=w.z), None

    def goal_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def frontiers_callback(self, msg):
        if self.stopping or msg.header.frame_id != "map":
            return
        candidates = tuple((p.position.x, p.position.y) for p in msg.poses)
        if candidates != self.frontier_list:
            self.get_logger().info(
                f"Travel-time received /frontier_list candidates={len(candidates)}"
            )
        self.frontier_list = candidates

    def update_selection(self):
        now = time.monotonic()
        if self.batch is not None:
            self.poll_plan(now)
            return
        if self.stopping or self.current_goal_active or not self.frontier_list or now < self.retry_at:
            return
        if self.grid is None:
            self.diagnose("Travel-time selector waiting: /map unavailable")
            return
        if not self.planner.server_is_ready():
            self.diagnose("Travel-time selector waiting: compute_path_to_pose server unavailable")
            return
        if not self.nav_client.server_is_ready():
            self.diagnose("Travel-time selector waiting: navigate_to_pose server unavailable")
            return
        motion, reason = self.motion_snapshot()
        if motion is None:
            self.diagnose(f"Travel-time selector waiting: {reason}")
            return
        candidates = [
            point for point in self.frontier_list
            if math.isfinite(point[0]) and math.isfinite(point[1])
            and math.dist(motion.xy, point) >= self.min_goal_distance
        ]
        if not candidates:
            self.diagnose(
                f"Travel-time selector waiting: {len(self.frontier_list)} candidates are within min_goal_distance={self.min_goal_distance:.2f}m"
            )
            return
        self.last_diagnostic = ""
        self.batch = SimpleNamespace(
            frontiers=self.frontier_list,
            candidates=iter(candidates),
            motion=motion,
            grid=self.grid,
            deadline=now + 8.0,
            request=None,
            result=None,
            handle=None,
            point=None,
            best_point=None,
            best_cost=math.inf,
            best_yaw=None,
            best_turn=0.0,
        )
        self.request_path()

    def request_path(self):
        batch = self.batch
        now = time.monotonic()
        if self.stopping or now >= batch.deadline:
            self.finish_batch()
            return
        point = next(batch.candidates, None)
        if point is None:
            self.finish_batch()
            return
        batch.point = point
        request = ComputePathToPose.Goal()
        request.start = PoseStamped()
        request.start.header.frame_id = "map"
        request.start.header.stamp = self.get_clock().now().to_msg()
        request.start.pose.position.x = batch.motion.xy[0]
        request.start.pose.position.y = batch.motion.xy[1]
        request.start.pose.orientation.w = math.cos(batch.motion.yaw / 2.0)
        request.start.pose.orientation.z = math.sin(batch.motion.yaw / 2.0)
        request.goal = self.goal_pose(*point, math.atan2(
            point[1] - batch.motion.xy[1], point[0] - batch.motion.xy[0]
        ))
        request.use_start = True
        request.planner_id = self.planner_id
        batch.request_deadline = min(batch.deadline, now + 1.0)
        batch.expired = False
        batch.cancel_sent = False
        batch.request = self.planner.send_goal_async(request)
        batch.handle = None
        batch.result = None

    def poll_plan(self, now):
        batch = self.batch
        if self.stopping or now >= batch.request_deadline:
            batch.expired = True
        if batch.handle is None:
            if not batch.request.done():
                return
            handle = batch.request.result()
            if not handle.accepted:
                self.request_path()
                return
            batch.handle = handle
            batch.result = handle.get_result_async()
        if not batch.result.done():
            if batch.expired and not batch.cancel_sent:
                batch.cancel_sent = True
                batch.handle.cancel_goal_async()
            return
        response = batch.result.result()
        if not batch.expired and response.status == GoalStatus.STATUS_SUCCEEDED:
            self.score_frontier(response.result.path)
        self.request_path()

    def score_frontier(self, path):
        batch = self.batch
        if path.header.frame_id != "map":
            return
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in path.poses]
        if not points or math.dist(points[-1], batch.point) > ENDPOINT_TOLERANCE_M:
            return
        try:
            points, connector = connect_start(points, batch.motion.xy, batch.grid, max_deviation_m=ENDPOINT_TOLERANCE_M)
            speed, _ = validate_motion_state(batch.motion.v, batch.motion.w)
            if connector["clearance_basis"] == "bounded_planner_start_proxy" and speed > 0.0:
                return
            timing = evaluate_path(
                points,
                batch.motion.yaw,
                None,
                batch.grid,
                batch.motion.v,
                batch.motion.w,
                goal_xy=batch.point,
            )
            cost = timing[self.cost_key]
        except (InvalidMotionState, InvalidTimingPath):
            return
        if math.isfinite(cost) and cost < batch.best_cost:
            batch.best_point, batch.best_cost = batch.point, cost
            batch.best_yaw = timing["arrival_yaw_rad"]
            geometry = timing["timing_witness_v3"]["geometry"]
            batch.best_turn = sum(abs(part.get("signed_turn_rad", 0.0)) for part in geometry)

    def finish_batch(self):
        batch = self.batch
        self.batch = None
        self.retry_at = time.monotonic() + 0.5
        if self.stopping or batch.best_point is None:
            return
        goal = NavigateToPose.Goal()
        goal.pose = self.goal_pose(*batch.best_point, batch.best_yaw)
        self.get_logger().info(
            f"Travel-time selected goal: ({batch.best_point[0]:.2f}, {batch.best_point[1]:.2f}), "
            f"estimated_cost={batch.best_cost:.2f}s, estimated_turn_rad={batch.best_turn:.2f}, "
            f"arrival_yaw_rad={batch.best_yaw:.2f}"
        )
        self.current_goal_active = True
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        try:
            handle = future.result()
        except Exception as exc:
            self.current_goal_active = False
            self.get_logger().warn(f"Travel-time goal request failed: {exc}")
            return
        if not handle.accepted:
            self.current_goal_active = False
            return
        self.current_goal_handle = handle
        handle.get_result_async().add_done_callback(self.result_callback)
        if self.stopping:
            self.cancel_navigation()

    def result_callback(self, future):
        self.current_goal_handle = None
        self.goal_cancel_sent = False
        self.current_goal_active = False

    def cancel_navigation(self):
        if self.current_goal_handle is not None and not self.goal_cancel_sent:
            self.goal_cancel_sent = True
            self.current_goal_handle.cancel_goal_async()

    def stop_selection(self, request, response):
        if (
            request.action != ControlExploration.Request.ACTION_STOP
            or request.delay_seconds != 0.0
            or request.quit_after_stop
        ):
            response.message = "The travel-time handoff supports immediate stop only"
            return response
        self.stopping = True
        self.cancel_navigation()
        response.accepted = True
        response.state = (
            ControlExploration.Request.STATE_STOPPING
            if self.current_goal_active or self.batch is not None
            else ControlExploration.Request.STATE_IDLE
        )
        return response

    def diagnose(self, message):
        if message != self.last_diagnostic:
            self.last_diagnostic = message
            self.get_logger().warn(message)


def main(args=None):
    rclpy.init(args=args)
    node = TravelTimeSelector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
