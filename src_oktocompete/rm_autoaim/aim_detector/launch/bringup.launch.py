from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 定义 aim_detector 核心节点
    aim_detector_node = Node(
        package="aim_detector",          # 包名（必须与你的功能包名一致）
        executable="aim_detector_node",  # 可执行文件名（与 CMakeLists 中 rclcpp_components_register_node 定义的 EXECUTABLE 一致）
        name="aim_detector_node",        # 节点名称（可自定义，用于区分多个实例）
        output="screen",                 # 日志输出到终端（方便查看启动日志和报错）
        parameters=[                     # （可选）节点参数（若你的节点需要参数，可在此添加）
            # 示例：{"debug": True, "image_topic": "/camera/image_raw"}
        ],
        remappings=[                     # （可选）话题重映射（若需要修改输入输出话题）
            # 示例：("input_image", "/camera/image_raw"), ("output_aims", "/detector/aims")
        ]
    )

    # 组装 Launch 描述（仅包含核心节点，无其他依赖）
    return LaunchDescription([
        aim_detector_node
    ])