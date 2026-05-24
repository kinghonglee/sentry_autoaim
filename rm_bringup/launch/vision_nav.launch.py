# Copyright (C) 2024 Zheng Yu
# Licensed under the Apache-2.0 License.

"""
视觉 + 导航组合启动文件
同时运行视觉和导航（使用已知地图）

使用方法:
ros2 launch rm_vision_bringup vision_nav.launch.py \
    world:=RMUL2026 \
    slam:=False \
    use_robot_state_pub:=True
"""

import os
import sys
from ament_index_python.packages import get_package_share_directory
sys.path.append(os.path.join(get_package_share_directory('rm_vision_bringup'), 'launch'))

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
from launch_ros.actions import ComposableNodeContainer

from common import node_params, launch_params, robot_state_publisher, aim_tracker_node, VISION_NAMESPACE


def generate_launch_description():
    world = LaunchConfiguration('world')
    slam = LaunchConfiguration('slam')
    use_robot_state_pub = LaunchConfiguration('use_robot_state_pub')

    declare_world_cmd = DeclareLaunchArgument(
        'world',
        default_value='RMUL2026',
        description='Select world: map file name (without extension) in pb2025_nav_bringup/map/reality/')

    declare_slam_cmd = DeclareLaunchArgument(
        'slam',
        default_value='False',
        description='Whether to run SLAM mode (set False for localization)')

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        'use_robot_state_pub',
        default_value='False',
        description='Whether to start robot state publisher (set False when using nav, which has its own)')

    params_file = os.path.join(
        get_package_share_directory('rm_camera'), 'config', 'camera_params.yaml')
    camera_info_url = 'package://rm_camera/config/camera_info.yaml'

    def get_camera_node(package, plugin):
        return ComposableNode(
            package=package,
            plugin=plugin,
            name='camera_node',
            namespace=VISION_NAMESPACE,
            parameters=[
                node_params,
                params_file,
                {'camera_info_url': camera_info_url}
            ],
            extra_arguments=[{'use_intra_process_comms': True}]
        )

    def get_camera_detector_container(camera_node):
        return ComposableNodeContainer(
            name='camera_detector_container',
            namespace=VISION_NAMESPACE,
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                camera_node,
                ComposableNode(
                    package='aim_detector',
                    plugin='rm_autoaim::aim_detector_node',
                    name='aim_detector',
                    namespace=VISION_NAMESPACE,
                    parameters=[node_params],
                    extra_arguments=[{'use_intra_process_comms': True}],
                    remappings=[
                        ('/image_raw', '/' + VISION_NAMESPACE + '/image_raw'),
                        ('/camera_info', '/' + VISION_NAMESPACE + '/camera_info'),
                    ]
                ),
            ],
            output='both',
            emulate_tty=True,
            on_exit=Shutdown(),
        )

    hik_camera_node = get_camera_node('rm_camera', 'rm_camera::camera_node')
    mv_camera_node = get_camera_node('mindvision_camera', 'mindvision_camera::MVCameraNode')

    if launch_params['camera'] == 'hik':
        cam_detector = get_camera_detector_container(hik_camera_node)
    elif launch_params['camera'] == 'mv':
        cam_detector = get_camera_detector_container(mv_camera_node)
    else:
        cam_detector = get_camera_detector_container(hik_camera_node)

    ballistic_solver_node = Node(
        package='ballistic_solver',
        executable='ballistic_solver_node',
        namespace=VISION_NAMESPACE,
        name='ballistic_solver',
        output='both',
        emulate_tty=True,
        parameters=[node_params],
    )

    rm_vision_bringup_dir = get_package_share_directory('rm_vision_bringup')
    nav_localization_launch_path = os.path.join(
        rm_vision_bringup_dir, 'launch', 'nav_localization.launch.py')

    nav_localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_localization_launch_path),
        launch_arguments={
            'slam': slam,
            'use_robot_state_pub': use_robot_state_pub,
            'world': world,
            'use_serial': 'False',
        }.items()
    )

    unified_serial_node = Node(
        package='rm_unified_serial',
        executable='rm_unified_serial_node',
        namespace=VISION_NAMESPACE,
        name='rm_unified_serial',
        output='both',
        emulate_tty=True,
        parameters=[{
            'timestamp_offset': 0.006,
            'device_name': '/dev/ttyACM0',
            'baud_rate': 921600,
            'flow_control': 'none',
            'parity': 'none',
            'stop_bits': '1',
            'use_lio': True,
            'target_frame': 'gimbal_yaw',
            'source_frame': 'camera_optical_frame',
        }],
    )

    game_decision_node = Node(
        package='game_decision',
        executable='game_decision_node',
        output='both',
        emulate_tty=True,
        parameters=[{
            'home_x': 0.0,
            'home_y': 0.0,
            'occupation_x': 5.65284,
            'occupation_y': -3.06309,
            'max_hp': 400.0,
            'hp_threshold_ratio': 0.40,
        }],
    )

    return LaunchDescription([
        declare_world_cmd,
        declare_slam_cmd,
        declare_use_robot_state_pub_cmd,

        robot_state_publisher,

        cam_detector,

        ballistic_solver_node,

        aim_tracker_node,

        unified_serial_node,

        game_decision_node,

        nav_localization_launch,
    ])