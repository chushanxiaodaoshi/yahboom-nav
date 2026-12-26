from ament_index_python.packages import get_package_share_path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import os
from ament_index_python.packages import get_package_share_directory

from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

print("---------------------robot_type = x3---------------------")
def generate_launch_description():
    imu_filter_config = os.path.join(
        get_package_share_directory('yahboomcar_bringup'),
        'param',
        'imu_filter_param.yaml'
    )

    imu_filter_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('imu_complementary_filter'), 'launch'),
            '/complementary_filter.launch.py'])
    )

    # 轮速提供车体前向速度和角速度，IMU 提供绕 z 轴的角速度，融合结果发布到 /odom。
    ekf_node = Node(
        package='robot_localization', executable='ekf_node',
        name='ekf_filter_node', output='screen',
        remappings=[('/odometry/filtered', '/odom')],
        parameters=[
            os.path.join(get_package_share_directory('robot_localization'), 'params', 'ekf.yaml'),
            {
                # Integrate wheel forward speed and yaw rate with the IMU rate.
                # Avoid counting wheel-integrated pose and wheel twist twice.
                'odom0_config': [False] * 6 + [True, False, False, False, False, True] + [False] * 3,
                'imu0_config': [False] * 11 + [True] + [False] * 3,
                # 实车四段转向回放中，原阈值会滤掉起转和换向时的轮速。这里调整的是观测拒绝门槛。
                # The upstream 1.542 gate rejected wheel twist at turn onset
                # and reversal. 20.0 was the smallest tested gate that
                # tracked all four recorded turns and settled at each stop.
                'odom0_twist_rejection_threshold': 20.0,
            },
        ],
    )



    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
        get_package_share_directory('yahboomcar_description'), 'launch'),
         '/description_launch.py'])
    )

    base_link_to_imu_tf_node = Node(
     package='tf2_ros',
     executable='static_transform_publisher',
     name='base_link_to_base_imu',
     arguments=['-0.002999', '-0.0030001','0.031701','0','0','0','base_link','imu_frame']
    )

    # 让相机朝下，避免挡住雷达的扫描平面。
    camera_down_node = Node(
        package='yahboomcar_bringup',
        executable='camera_down',
        name='camera_down',
        condition=IfCondition(LaunchConfiguration('point_camera_down')),
        output='screen',
        parameters=[{
            'tilt_angle': -80,
            'publish_period': 1.0,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('point_camera_down', default_value='true'),
        imu_filter_node,
        ekf_node,
        base_link_to_imu_tf_node,
        description_launch,
        camera_down_node
    ])
