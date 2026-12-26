import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent
from launch.events import Shutdown
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def navigation_parameters(package_path, nav2_param_path, prediction):
    # Keep instantaneous returns for local safety. In prediction mode, global
    # clearing must still see rays suppressed by the stationary-return filter.
    layer = 'global_costmap.global_costmap.ros__parameters.obstacle_layer.'
    # 启用预测后，定位节点输出的指令先经过让行检查，再送到近场保护节点。
    monitor_input = PythonExpression([
        "'cmd_vel_predicted' if '", prediction, "' == 'true' else 'cmd_vel_checked_input'"
    ])
    planner = PythonExpression([
        "'yahboom_path_controller::CrossingPlanner' if '", prediction,
        "' == 'true' else 'nav2_navfn_planner/NavfnPlanner'"
    ])
    global_scan = PythonExpression([
        "'/scan_persistent' if '", prediction, "' == 'true' else '/scan_nav'"
    ])
    # 预测模式下，全局障碍层用 scan 标记持续回波，用 raw 清除射线经过的旧障碍。
    sources = PythonExpression([
        "'scan raw' if '", prediction, "' == 'true' else 'scan'"
    ])
    return RewrittenYaml(
        source_file=nav2_param_path, root_key='',
        param_rewrites={
            layer + 'observation_sources': sources,
            layer + 'scan.topic': global_scan,
            layer + 'scan.clearing': PythonExpression(["'", prediction, "' != 'true'"]),
            'planner_server.ros__parameters.GridBased.plugin': planner,
            'cmd_vel_in_topic': monitor_input,
            'default_nav_to_pose_bt_xml': os.path.join(package_path, 'params', 'navigate_fast.xml'),
        }, convert_types=True)


def generate_launch_description():
    package_path = get_package_share_directory('yahboomcar_nav')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    namespece = LaunchConfiguration('namespece', default='')
    map_yaml_path = LaunchConfiguration('maps')
    nav2_param_path = LaunchConfiguration('params_file', default=os.path.join(
        package_path, 'params', 'dwb_nav_params.yaml'))
    prediction = LaunchConfiguration('dynamic_prediction')
    configured_params = navigation_parameters(package_path, nav2_param_path, prediction)

    # 跟踪路径和执行恢复动作时，速度指令都要先交给 field_tracker 检查定位状态。
    nav_nodes = [
        ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_localized_input')]),
        ('nav2_planner', 'planner_server', []),
        ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_localized_input')]),
        ('nav2_bt_navigator', 'bt_navigator', []),
    ]

    scan_timing = {
        'legacy_scan_period': (0.0, float),
        'legacy_scan_end_index': (0, int),
        'legacy_scan_end_delay': (0.0, float),
    }
    tracker_params = {name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                      for name, (_, kind) in scan_timing.items()}

    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=str(default))
          for name, (default, _) in scan_timing.items()],
        DeclareLaunchArgument('dynamic_prediction', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('use_sim_time', default_value=use_sim_time,
                              description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument('namespece', default_value=namespece,
                              description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument('maps',
                              description='Full path to map file to load'),
        DeclareLaunchArgument('params_file', default_value=nav2_param_path,
                              description='Full path to param file to load'),

        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[nav2_param_path, {'yaml_filename': map_yaml_path,
                                           'use_sim_time': use_sim_time}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization',
             parameters=[{'autostart': True, 'node_names': ['map_server'],
                          'use_sim_time': use_sim_time}]),
        # 两种模式都保留近场保护。保护节点退出时，一并关闭本次导航启动的节点。
        Node(package='yahboomcar_nav', executable='motion_guard', output='both',
             parameters=[configured_params, {'use_sim_time': use_sim_time}],
             on_exit=[EmitEvent(event=Shutdown(reason='Motion guard exited'))]),
        Node(package='yahboomcar_nav', executable='predictive_yield', output='screen',
             condition=IfCondition(prediction),
             parameters=[{'use_sim_time': use_sim_time}]),
        Node(package='yahboomcar_nav', executable='field_tracker', output='both',
             on_exit=[EmitEvent(event=Shutdown(reason='Field tracker exited'))],
             parameters=[{'use_sim_time': use_sim_time}, tracker_params]),
        *[Node(package=package, executable=executable, name=executable,
               output='screen', parameters=[configured_params, {'use_sim_time': use_sim_time}],
               remappings=remappings) for package, executable, remappings in nav_nodes],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'autostart': True, 'use_sim_time': use_sim_time,
                          'node_names': [item[1] for item in nav_nodes]}]),
        Node(package='yahboomcar_nav', executable='scan_filter', output='screen'),
        Node(package='yahboomcar_nav', executable='relocalize', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),
        Node(
     package='tf2_ros',
     executable='static_transform_publisher',
     name='base_link_to_base_laser',
     arguments=['-0.0046412', '0' , '0.094079','0','0','0','base_link','laser_frame']
    )
    ])
