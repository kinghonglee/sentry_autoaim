import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command
from launch_ros.actions import Node

launch_params = yaml.safe_load(open(os.path.join(
    get_package_share_directory('rm_vision_bringup'), 'config', 'launch_params.yaml')))

VISION_NAMESPACE = 'vision'

robot_description = Command(['xacro ', os.path.join(
    get_package_share_directory('rm_gimbal_description'), 'urdf', 'rm_gimbal.urdf.xacro'),
    ' livox_xyz:=', launch_params['gimbal2livox']['xyz'],
    ' livox_rpy:=', launch_params['gimbal2livox']['rpy'],
    ' camera_xyz:=', launch_params['gimbal2camera']['xyz'],
    ' camera_rpy:=', launch_params['gimbal2camera']['rpy']])

robot_state_publisher = Node(
    package='robot_state_publisher',
    executable='robot_state_publisher',
    namespace=VISION_NAMESPACE,
    parameters=[{'robot_description': robot_description,
                 'publish_frequency': 1000.0}]
)

node_params = os.path.join(
    get_package_share_directory('rm_vision_bringup'), 'config', 'node_params.yaml')

aim_tracker_node = Node(
    package='aim_tracker',
    executable='aim_tracker_node',
    namespace=VISION_NAMESPACE,
    output='both',
    name='aim_tracker',
    emulate_tty=True,
    parameters=[node_params],
)
