"""Read live parameters from the running ROS nodes without changing them."""
import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python

checks = {
    "slam_toolbox": ["scan_topic", "odom_frame", "base_frame", "map_frame", "do_loop_closing",
                     "max_laser_range", "use_sim_time"],
    "planner_server": ["GridBased.plugin", "GridBased.allow_unknown", "use_sim_time"],
    "controller_server": ["FollowPath.plugin", "FollowPath.desired_linear_vel", "use_sim_time"],
    "frontier_explorer": ["selection_mode", "occ_threshold", "frontier_selection_min_distance",
                          "control_service_enabled", "use_sim_time"],
}
rclpy.init()
node = rclpy.create_node("theory_read_only_parameter_check")
for target, names in checks.items():
    client = node.create_client(GetParameters, f"/{target}/get_parameters")
    if not client.wait_for_service(timeout_sec=5.):
        print(f"{target}: unavailable")
        continue
    future = client.call_async(GetParameters.Request(names=names))
    rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
    if future.done() and future.result() is not None:
        for name, value in zip(names, future.result().values):
            print(f"{target}.{name} = {parameter_value_to_python(value)!r}")
node.destroy_node()
rclpy.shutdown()
