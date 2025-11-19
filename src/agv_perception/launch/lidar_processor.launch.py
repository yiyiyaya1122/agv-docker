from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # 启动激光雷达模拟器节点
        Node(
            package='agv_perception',
            executable='lidar_simulator',
            name='lidar_simulator',
            output='screen',
        ),
        # 启动激光雷达处理节点
        Node(
            package='agv_perception',
            executable='lidar_processor',
            name='lidar_processor',
            output='screen',
        ),
    ])

