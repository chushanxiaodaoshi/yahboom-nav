"""Exercise the installed launch configuration consumed by ros2 launch."""
from pathlib import Path
import runpy

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.substitutions import LaunchConfiguration
import pytest
import yaml


@pytest.mark.parametrize('enabled', [True, False])
def test_installed_prediction_routing(enabled):
    share = Path(get_package_share_directory('yahboomcar_nav'))
    config = 'params/dwb_nav_params.yaml'
    launch = 'launch/navigation_dwb_launch.py'
    for name in (config, launch, 'launch/navigation_all_launch.py'):
        assert (share / name).read_bytes() == (Path(__file__).resolve().parents[1] / name).read_bytes()

    module = runpy.run_path(str(share / launch))
    context = LaunchContext()
    context.launch_configurations['dynamic_prediction'] = str(enabled).lower()
    rewritten = module['navigation_parameters'](
        str(share), str(share / config), LaunchConfiguration('dynamic_prediction'))
    temp = Path(rewritten.perform(context))
    try:
        params = yaml.safe_load(temp.read_text())
    finally:
        temp.unlink()

    def sources(name):
        layer = params[name][name]['ros__parameters']['obstacle_layer']
        return {layer[key]['topic']: (layer[key]['marking'], layer[key]['clearing'])
                for key in layer['observation_sources'].split()}

    assert sources('local_costmap') == {'/scan_nav': (True, True)}
    # The observation buffer rejects +Z laser returns before raytracing,
    # even on a clearing-only source. Simulating a laser at z=0 hides this.
    layer = params['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']
    for key in layer['observation_sources'].split():
        beam_height = 0.05 + 0.094079
        assert layer[key].get('min_obstacle_height', 0.) <= beam_height
        assert layer[key].get('max_obstacle_height', 0.) >= beam_height
    if enabled:
        assert layer['raw']['max_obstacle_height'] == layer['scan']['max_obstacle_height']
    planner = params['planner_server']['ros__parameters']['GridBased']['plugin']
    gate = params['motion_guard']['ros__parameters']['cmd_vel_in_topic']
    if enabled:
        assert sources('global_costmap') == {
            '/scan_persistent': (True, False), '/scan_nav': (False, True)}
        assert planner == 'yahboom_path_controller::CrossingPlanner'
        assert gate == 'cmd_vel_predicted'
    else:
        assert sources('global_costmap') == {'/scan_nav': (True, True)}
        assert planner == 'nav2_navfn_planner/NavfnPlanner'
        assert gate == 'cmd_vel_checked_input'
