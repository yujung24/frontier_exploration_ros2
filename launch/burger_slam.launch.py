"""Use the Burger laser range and update SLAM during short frontier approaches."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    defaults = os.path.join(get_package_share_directory('slam_toolbox'),
                            'config', 'mapper_params_online_async.yaml')
    params = RewrittenYaml(
        source_file=defaults,
        param_rewrites={'minimum_travel_distance': '0.15', 'minimum_travel_heading': '0.25',
                        'map_update_interval': '1.0', 'max_laser_range': '3.45',
                        'do_loop_closing': LaunchConfiguration('slam_loop_closing')},
        convert_types=True)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'slam_loop_closing',
            default_value=EnvironmentVariable('FRONTIER_SLAM_LOOP_CLOSING', default_value='true'),
        ),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen', parameters=[params, {'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
