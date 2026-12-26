import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(package_name, launch_file, arguments=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory(package_name),
                'launch',
                launch_file,
            )
        ),
        launch_arguments=(arguments or {}).items(),
    )


def generate_launch_description():
    maps = LaunchConfiguration('maps')
    # 实车未标定每束激光的采样时刻。默认不为缺少时序的扫描指定假定周期。
    scan_timing = {
        'legacy_scan_period': '0.0',
        'legacy_scan_end_index': '0',
        'legacy_scan_end_delay': '0.0',
    }
    navigation_args = {'maps': maps, 'dynamic_prediction': LaunchConfiguration('dynamic_prediction')}
    navigation_args.update({name: LaunchConfiguration(name) for name in scan_timing})
    return LaunchDescription([
        DeclareLaunchArgument('dynamic_prediction', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument(
            'maps',
            description='Absolute path to the occupancy-grid YAML map',
        ),
        *[DeclareLaunchArgument(name, default_value=default)
          for name, default in scan_timing.items()],
        include('yahboomcar_bringup', 'yahboomcar_bringup_launch.py'),
        include('yahboomcar_nav', 'navigation_dwb_launch.py', navigation_args),
        include('yahboomcar_nav', 'display_launch.py'),
    ])
