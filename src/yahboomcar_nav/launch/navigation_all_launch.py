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
    return LaunchDescription([
        DeclareLaunchArgument(
            'maps',
            description='Absolute path to the occupancy-grid YAML map',
        ),
        include('yahboomcar_bringup', 'yahboomcar_bringup_launch.py'),
        include('yahboomcar_nav', 'navigation_dwb_launch.py', {'maps': maps}),
        include('yahboomcar_nav', 'display_launch.py'),
    ])
