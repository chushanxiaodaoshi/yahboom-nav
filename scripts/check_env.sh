#!/usr/bin/env bash
# 仅检查本机依赖和配置文件。不会启动 ROS 节点、启动容器或发出速度指令。
set -eo pipefail

if [[ $# -gt 1 || ($# -eq 1 && $1 != --robot) ]]; then
    echo "用法: $0 [--robot]" >&2
    exit 2
fi
if [[ ! -r /opt/ros/humble/setup.bash ]]; then
    echo "缺少 /opt/ros/humble/setup.bash，请先准备 ROS 2 Humble。" >&2
    exit 1
fi
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"

python3 - "$@" <<'PY'
import importlib
from pathlib import Path
import shutil
import sys

robot = '--robot' in sys.argv
errors = []
print(f'Python {sys.version.split()[0]}  {sys.executable}')
for exe in ['cmake', 'g++', 'colcon', 'ros2'] + (['docker', 'ss', 'sudo'] if robot else []):
    if not shutil.which(exe):
        errors.append(f'未找到命令 {exe}')

modules = ['ament_index_python.packages', 'rclpy', 'launch_ros', 'nav2_common.launch',
           'tf2_ros', 'sensor_msgs_py.point_cloud2', 'cv2', 'numpy', 'scipy.optimize',
           'scipy.ndimage', 'yaml', 'setuptools', 'pytest']
if robot:
    modules.append('tkinter')
for name in modules:
    try:
        importlib.import_module(name)
    except Exception as exc:
        errors.append(f'导入 {name} 失败，{exc}')

# 区分编译、离线测试所需的包，以及启动实车时加载的包。
packages = ['ament_cmake', 'nav2_core', 'nav2_navfn_planner', 'nav2_bringup',
            'nav2_regulated_pure_pursuit_controller', 'pluginlib', 'tf2_geometry_msgs',
            'geometry_msgs', 'nav_msgs', 'action_msgs', 'sensor_msgs', 'std_msgs',
            'std_srvs', 'visualization_msgs']
if robot:
    packages += ['nav2_controller', 'nav2_planner', 'nav2_behaviors', 'nav2_bt_navigator',
                 'nav2_lifecycle_manager', 'nav2_map_server', 'joint_state_publisher',
                 'robot_state_publisher', 'xacro', 'rviz2', 'slam_gmapping',
                 'imu_complementary_filter', 'robot_localization']
shares = {}
if 'ament_index_python.packages' in sys.modules:
    from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
    for name in packages:
        try:
            shares[name] = Path(get_package_share_directory(name))
        except PackageNotFoundError:
            errors.append(f'ROS 环境中未找到 {name}')

if robot:
    # 这两个文件来自外部工作空间，同名的系统包可能没有厂家的话题配置。
    for name, rel in [('imu_complementary_filter', 'launch/complementary_filter.launch.py'),
                      ('robot_localization', 'params/ekf.yaml')]:
        if name not in shares:
            continue
        path = shares[name] / rel
        print(path)
        if not path.is_file():
            errors.append(f'缺少 {path}')
        elif name == 'robot_localization' and 'yaml' in sys.modules:
            import yaml
            try:
                params = yaml.safe_load(path.read_text())['ekf_filter_node']['ros__parameters']
                for key, topic in [('odom0', '/odom_raw'), ('imu0', '/imu/data')]:
                    if params.get(key) != topic:
                        errors.append(f'{path} 中 {key} 与实车话题 {topic} 不一致')
            except (OSError, yaml.YAMLError, TypeError, KeyError) as exc:
                errors.append(f'无法读取 EKF 配置，{exc}')

if errors:
    for error in errors:
        print(f'[缺项] {error}', file=sys.stderr)
    sys.exit(1)
print('本机实车依赖检查通过，尚未检查容器、网络和传感器。' if robot else '编译和离线测试依赖检查通过。')
PY
