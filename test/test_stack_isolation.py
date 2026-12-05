"""機器を起動せずlaunchを展開し、実機とGazeboの通信・TF・速度指令の分離を検査する。"""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    OpaqueFunction, SetEnvironmentVariable, SetLaunchConfiguration,
)
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node


_PACKAGES = ('simulation', 'mirs', 'nodding_lidar', 'coverage')


def _value(context, value):
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def _load(package, name):
    path = Path(get_package_share_directory(package)) / 'launch' / name
    spec = importlib.util.spec_from_file_location(package + name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def _expand(package, name, overrides=None):
    """自作launchだけを展開し、プロセス実行の代わりに構成と環境を返す。"""
    context = LaunchContext()
    context.launch_configurations.update(overrides or {})
    context.environment['ROS_DOMAIN_ID'] = '91' if package != 'simulation' else '90'
    nodes, includes = [], []

    def visit(action):
        condition = getattr(action, "condition", None)
        if condition is not None and not condition.evaluate(context):
            return
        if isinstance(action, Node):
            nodes.append((_value(context, action.node_executable),
                          dict(context.launch_configurations), dict(context.environment), action))
            return
        if isinstance(action, IncludeLaunchDescription):
            children = action.execute(context)
            location = action.launch_description_source.location
            if any('/share/' + p + '/launch/' in location or
                   '/original/' + p + '/launch/' in location for p in _PACKAGES):
                for child in children:
                    visit(child)
            else:
                # Nav2等の外部launchは起動せず、渡された引数だけを記録する。
                args = {k: _value(context, v) for k, v in action.launch_arguments}
                includes.append((location, args, dict(context.environment)))
            return
        if isinstance(action, (DeclareLaunchArgument, SetLaunchConfiguration,
                               SetEnvironmentVariable, OpaqueFunction, GroupAction)):
            for child in action.execute(context) or []:
                visit(child)
            return
        if isinstance(action, LaunchDescription):
            for child in action.entities:
                visit(child)
            return
        if isinstance(action, ExecuteProcess):
            return
        # GroupActionが返すPush/Popで設定と環境の復元だけを実行する。
        if type(action).__name__.startswith(('Push', 'Pop')):
            action.execute(context)

    visit(_load(package, name))
    return nodes, includes


@pytest.mark.parametrize('launch_file', ['coverage_2d.launch.py', 'coverage_3d.launch.py',
                                         'coverage_3d_linefit.launch.py'])
def test_simulation_coverage_never_starts_hardware_by_default(tmp_path, launch_file):
    """各清掃入口で実機用資源を起動せず、Domain 91と専用設定を使う。"""
    database = tmp_path / 'map.db'
    database.touch()  # launchのパス検査用。RTAB-Mapプロセスは起動しない。
    nodes, includes = _expand('simulation', launch_file, {'database_path': str(database)})
    assert nodes
    assert all(env['ROS_DOMAIN_ID'] == '91' for _, _, env, _ in nodes)
    assert not any(exe in ('micro_ros_agent', 'serial_angle_bridge', 'servo_node',
                           'ble_receiver_node', 'scan_safety_guard') for exe, *_ in nodes)
    assert not any('ble_receiver.launch.py' in loc or 'sllidar_s1' in loc for loc, *_ in includes)
    fox = next(args for loc, args, _ in includes if 'foxglove_bridge_launch' in loc)
    assert fox['port'] == '8766'
    nav_args = next(args for loc, args, _ in includes if 'navigation_launch.py' in loc)
    assert str(Path(get_package_share_directory('simulation')) / 'config') in nav_args['params_file']
    assert all(env['ROS_DOMAIN_ID'] == '91' for _, _, env in includes)
    if launch_file != 'coverage_2d.launch.py':
        assert sum(exe == 'ekf_node' for exe, *_ in nodes) == 1
        assert sum(exe == 'rtabmap' for exe, *_ in nodes) == 1
        assert not any('localization_launch.py' in loc for loc, *_ in includes)
