# Copyright (C) 2024 Zheng Yu
# Licensed under the Apache-2.0 License.

"""
导航建图模式启动文件
边建图边导航模式

使用方法:
ros2 launch rm_vision_bringup nav_mapping.launch.py \
    slam:=True \
    use_robot_state_pub:=True
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    slam = LaunchConfiguration('slam')
    use_robot_state_pub = LaunchConfiguration('use_robot_state_pub')

    declare_slam_cmd = DeclareLaunchArgument(
        'slam',
        default_value='True',
        description='Whether to run SLAM mode')

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        'use_robot_state_pub',
        default_value='True',
        description='Whether to start robot state publisher')

    nav_bringup_dir = get_package_share_directory('pb2025_nav_bringup')
    nav_bringup_launch = os.path.join(
        nav_bringup_dir, 'launch', 'rm_navigation_reality_launch.py')

    nav_mapping_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_bringup_launch),
        launch_arguments={
            'slam': slam,
            'use_robot_state_pub': use_robot_state_pub,
        }.items()
    )

    unified_serial_node = Node(
        package='rm_unified_serial',
        executable='rm_unified_serial_node',
        name='rm_unified_serial',
        output='both',
        emulate_tty=True,
        parameters=[{
            'timestamp_offset': 0.006,
            'device_name': '/dev/ttyACM0',
            'baud_rate': 115200,
            'flow_control': 'none',
            'parity': 'none',
            'stop_bits': '1',
            'use_lio': True
        }],
    )

    return LaunchDescription([
        declare_slam_cmd,
        declare_use_robot_state_pub_cmd,
        nav_mapping_launch,
        unified_serial_node,
    ])