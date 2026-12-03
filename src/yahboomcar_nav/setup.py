import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'yahboomcar_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob(os.path.join('launch', '*.*'))),
        (os.path.join('share', package_name, 'params'),
         glob(os.path.join('params', '*.*'))),
        (os.path.join('share', package_name, 'rviz'),
         glob(os.path.join('rviz', '*.rviz*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yahboom',
    maintainer_email='yahboom@todo.todo',
    description='Mapping and Nav2 baseline for the Yahboom MicroROS robot',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'motion_guard = yahboomcar_nav.motion_guard:main',
            'stop_car = yahboomcar_nav.stop_car:main',
            'scan_filter = yahboomcar_nav.scan_filter:main',
            'relocalize = yahboomcar_nav.relocalize:main',
            'field_tracker = yahboomcar_nav.field_tracker:main',
            'predictive_yield = yahboomcar_nav.predictive_yield:main',
        ],
    },
)
