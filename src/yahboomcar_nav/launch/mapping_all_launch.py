import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def _include(package_name, launch_file):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory(package_name),
                'launch',
                launch_file,
            )
        )
    )


def generate_launch_description():
    return LaunchDescription([
        _include('yahboomcar_bringup', 'yahboomcar_bringup_launch.py'),
        _include('yahboomcar_nav', 'map_gmapping_launch.py'),
        _include('yahboomcar_nav', 'display_launch.py'),
    ])
