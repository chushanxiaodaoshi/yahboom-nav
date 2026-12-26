import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    gmapping_params = os.path.join(
        get_package_share_directory('yahboomcar_nav'),
        'params',
        'gmapping_params.yaml',
    )

    return LaunchDescription([
        Node(
            package='slam_gmapping',
            executable='slam_gmapping',
            name='slam_gmapping',
            output='screen',
            parameters=[gmapping_params],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            # 建图和导航使用同一组雷达安装偏移，避免同一面墙在两个阶段投影到不同位置。
            name='base_link_to_base_laser',
            arguments=[
                '-0.0046412', '0', '0.094079',
                '0', '0', '0',
                'base_link', 'laser_frame',
            ],
        ),
    ])
