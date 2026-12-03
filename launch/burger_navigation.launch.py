import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    nav2_share = get_package_share_directory("nav2_bringup")
    params_file = RewrittenYaml(
        source_file=os.path.join(nav2_share, "params", "nav2_params.yaml"),
        param_rewrites={
            "robot_radius": "0.10",
            "inflation_radius": "0.35",
            "global_costmap.global_costmap.ros__parameters.obstacle_layer.enabled":
                LaunchConfiguration("global_scan_obstacles"),
            # Approach frontier viewpoints closely enough to see through doorways.
            "controller_server.ros__parameters.general_goal_checker.xy_goal_tolerance": "0.10",
            "required_movement_radius": "0.10",
            "movement_time_allowance": "15.0",
            # Allow plan and controller actions to acknowledge while costmaps update.
            "default_server_timeout": "1000",
            "controller_server.ros__parameters.FollowPath.plugin": (
                "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
            ),
            "controller_server.ros__parameters.FollowPath.desired_linear_vel": "0.24",
            "controller_server.ros__parameters.FollowPath.use_rotate_to_heading": "true",
            "controller_server.ros__parameters.FollowPath.rotate_to_heading_min_angle": "0.55",
            "controller_server.ros__parameters.FollowPath.rotate_to_heading_angular_vel": "0.8",
            "controller_server.ros__parameters.FollowPath.lookahead_dist": "0.45",
            "controller_server.ros__parameters.FollowPath.use_collision_detection": "true",
            "planner_server.ros__parameters.GridBased.plugin": "nav2_smac_planner/SmacPlanner2D",
            "planner_server.ros__parameters.GridBased.allow_unknown": "false",
        },
        convert_types=True,
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument(
            "global_scan_obstacles",
            default_value=EnvironmentVariable("FRONTIER_GLOBAL_SCAN_OBSTACLES", default_value="true"),
            description="Mark laser obstacles in the global costmap. The local layer stays active.",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, "launch", "navigation_launch.py")
            ),
            launch_arguments={
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "params_file": params_file,
            }.items(),
        ),
    ])
