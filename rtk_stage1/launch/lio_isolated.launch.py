"""Headless isolated Faster-LIO launch (no RViz). Mirror of factory mapping_c16 launch.

The factory Faster-LIO copy in rtk_stage1_ws adds only a pcd_save.output_path
parameter so PCD output is written into the isolated session directory.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    declare_config = DeclareLaunchArgument(
        'config_file', description='Path to the isolated Faster-LIO YAML config')
    node = Node(
        package='faster_lio',
        executable='run_mapping_online',
        name='faster_lio_online',
        output='screen',
        parameters=[LaunchConfiguration('config_file')],
    )
    return LaunchDescription([declare_config, node])
