"""
视觉单独启动文件
只启动视觉相关节点（相机、检测器、追踪器、串口）

使用方法:
ros2 launch rm_vision_bringup vision_only.launch.py
"""

import os
import sys
from ament_index_python.packages import get_package_share_directory
sys.path.append(os.path.join(get_package_share_directory('rm_vision_bringup'), 'launch'))

from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
from launch_ros.actions import ComposableNodeContainer
from launch.actions import Shutdown

from common import node_params, launch_params, robot_state_publisher, aim_tracker_node, VISION_NAMESPACE


def generate_launch_description():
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

    serial_driver_node = Node(
        package='rm_unified_serial',
        executable='rm_unified_serial_node',
        namespace=VISION_NAMESPACE,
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
            'use_lio': False,
            'target_frame': 'vision_gimbal_link',
            'source_frame': 'vision_camera_optical_frame',
        }],
    )

    delay_serial_node = TimerAction(
        period=1.5,
        actions=[serial_driver_node],
    )

    ballistic_solver_node = Node(
        package='ballistic_solver',
        executable='ballistic_solver_node',
        namespace=VISION_NAMESPACE,
        name='ballistic_solver',
        output='both',
        emulate_tty=True,
        parameters=[node_params],
    )

    delay_aim_tracker_node = TimerAction(
        period=2.0,
        actions=[aim_tracker_node],
    )

    return LaunchDescription([
        robot_state_publisher,
        cam_detector,
        ballistic_solver_node,
        delay_serial_node,
        delay_aim_tracker_node,
    ])