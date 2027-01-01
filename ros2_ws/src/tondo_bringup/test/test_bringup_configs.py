"""Standalone config/launch sanity tests for tondo_bringup.

These run without a ROS 2 installation (no rclpy import): they only parse YAML,
XML and byte-compile the launch files.
"""

import os
import py_compile
import xml.etree.ElementTree as ET

import pytest
import yaml

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
SRC_ROOT = os.path.abspath(os.path.join(PKG_ROOT, '..'))
CONFIG_DIR = os.path.join(PKG_ROOT, 'config')
LAUNCH_DIR = os.path.join(PKG_ROOT, 'launch')

FRAMES = ('base_link', 'odom', 'map')
SCAN_TOPIC = '/scan'
ROBOT_RADIUS = 0.25


def _load_yaml(name):
    with open(os.path.join(CONFIG_DIR, name), 'r') as handle:
        return yaml.safe_load(handle)


def _flat_values(node):
    if isinstance(node, dict):
        for value in node.values():
            yield from _flat_values(value)
    elif isinstance(node, list):
        for value in node:
            yield from _flat_values(value)
    else:
        yield node


def _find_key(node, key):
    """Return every value stored under `key` anywhere in a nested mapping."""
    found = []
    if isinstance(node, dict):
        for name, value in node.items():
            if name == key:
                found.append(value)
            found.extend(_find_key(value, key))
    elif isinstance(node, list):
        for value in node:
            found.extend(_find_key(value, key))
    return found


def test_config_files_exist():
    for name in ('slam_toolbox.yaml', 'nav2_params.yaml'):
        assert os.path.isfile(os.path.join(CONFIG_DIR, name))


def test_launch_files_exist():
    for name in ('robot.launch.py', 'slam.launch.py', 'nav2.launch.py'):
        assert os.path.isfile(os.path.join(LAUNCH_DIR, name))


@pytest.mark.parametrize('name', ['slam_toolbox.yaml', 'nav2_params.yaml'])
def test_yaml_parses_cleanly(name):
    config = _load_yaml(name)
    assert isinstance(config, dict)
    assert config


@pytest.mark.parametrize('name', ['slam_toolbox.yaml', 'nav2_params.yaml'])
def test_yaml_declares_expected_frames(name):
    values = set(_flat_values(_load_yaml(name)))
    for frame in FRAMES:
        assert frame in values, '%s missing frame %s' % (name, frame)


@pytest.mark.parametrize('name', ['slam_toolbox.yaml', 'nav2_params.yaml'])
def test_yaml_uses_scan_topic(name):
    values = set(_flat_values(_load_yaml(name)))
    assert SCAN_TOPIC in values, '%s missing scan topic %s' % (name, SCAN_TOPIC)


def test_slam_toolbox_frames_and_mode():
    config = _load_yaml('slam_toolbox.yaml')
    slam = config['slam_toolbox']['ros__parameters']
    assert slam['odom_frame'] == 'odom'
    assert slam['map_frame'] == 'map'
    assert slam['base_frame'] == 'base_link'
    assert slam['scan_topic'] == SCAN_TOPIC
    assert slam['mode'] == 'mapping'
    assert slam['max_laser_range'] == 12.0
    assert slam['throttle_scans'] == 1
    assert slam['transform_publish_period'] == 0.05
    assert slam['map_update_interval'] == 3.0


def test_nav2_frames_and_radius():
    config = _load_yaml('nav2_params.yaml')

    assert _find_key(config['amcl'], 'base_frame_id') == ['base_link']
    assert _find_key(config['amcl'], 'odom_frame_id') == ['odom']
    assert _find_key(config['amcl'], 'global_frame_id') == ['map']

    assert _find_key(config['local_costmap'], 'global_frame') == ['odom']
    assert _find_key(config['global_costmap'], 'global_frame') == ['map']
    assert _find_key(config['local_costmap'], 'robot_base_frame') == ['base_link']
    assert _find_key(config['global_costmap'], 'robot_base_frame') == ['base_link']

    for section in ('local_costmap', 'global_costmap'):
        radii = _find_key(config[section], 'robot_radius')
        assert radii and all(radius == ROBOT_RADIUS for radius in radii)

    assert _find_key(config['bt_navigator'], 'global_frame') == ['map']
    assert _find_key(config['bt_navigator'], 'robot_base_frame') == ['base_link']


def test_nav2_pi5_frequencies():
    config = _load_yaml('nav2_params.yaml')
    assert _find_key(config['controller_server'], 'controller_frequency') == [10.0]
    assert _find_key(config['local_costmap'], 'update_frequency') == [5.0]
    assert _find_key(config['global_costmap'], 'update_frequency') == [5.0]


def test_package_xml_files_are_valid_xml():
    package_xmls = [
        os.path.join(PKG_ROOT, 'package.xml'),
        os.path.join(SRC_ROOT, 'tondo_description', 'package.xml'),
        os.path.join(SRC_ROOT, 'diff_drive_bridge', 'package.xml'),
        os.path.join(SRC_ROOT, 'odrive_pkg', 'package.xml'),
        os.path.join(SRC_ROOT, 'joystick_pkg', 'package.xml'),
    ]
    for path in package_xmls:
        assert os.path.isfile(path), 'missing %s' % path
        root = ET.parse(path).getroot()
        assert root.tag == 'package'
        assert root.get('format') == '3'
        name = root.find('name')
        assert name is not None and name.text
        assert root.find('version') is not None
        assert root.find('maintainer') is not None
        assert root.find('license') is not None
        assert root.find('export/build_type') is not None


def test_tondo_bringup_package_declares_runtime_deps():
    root = ET.parse(os.path.join(PKG_ROOT, 'package.xml')).getroot()
    exec_deps = {dep.text for dep in root.findall('exec_depend')}
    expected = {
        'launch',
        'launch_ros',
        'tondo_description',
        'diff_drive_bridge',
        'odrive_pkg',
        'joystick_pkg',
        'slam_toolbox',
        'nav2_bringup',
    }
    assert expected.issubset(exec_deps)
    assert root.find('export/build_type').text == 'ament_python'


def test_tondo_description_package_declares_description_deps():
    root = ET.parse(
        os.path.join(SRC_ROOT, 'tondo_description', 'package.xml')
    ).getroot()
    deps = {dep.text for dep in list(root.findall('exec_depend')) + list(root.findall('depend'))}
    for expected in ('xacro', 'robot_state_publisher', 'rviz2'):
        assert expected in deps
    # The bridge publishes /joint_states; no second joint publisher is needed.
    assert 'joint_state_publisher' not in deps


def test_diff_drive_bridge_package_declares_tf_transformations():
    root = ET.parse(
        os.path.join(SRC_ROOT, 'diff_drive_bridge', 'package.xml')
    ).getroot()
    deps = {dep.text for dep in root.findall('depend')}
    assert 'tf_transformations' in deps
    assert 'tf2_ros' in deps


def test_bringup_setup_installs_launch_and_config():
    with open(os.path.join(PKG_ROOT, 'setup.py'), 'r') as handle:
        setup_source = handle.read()
    assert 'launch' in setup_source
    assert 'config' in setup_source
    assert 'share' in setup_source


@pytest.mark.parametrize(
    'name', ['robot.launch.py', 'slam.launch.py', 'nav2.launch.py']
)
def test_launch_files_compile(name):
    py_compile.compile(os.path.join(LAUNCH_DIR, name), doraise=True)


def test_description_launch_file_compiles():
    py_compile.compile(
        os.path.join(SRC_ROOT, 'tondo_description', 'launch', 'display.launch.py'),
        doraise=True,
    )


def test_description_launch_has_no_tf_remapping():
    path = os.path.join(SRC_ROOT, 'tondo_description', 'launch', 'display.launch.py')
    with open(path, 'r') as handle:
        source = handle.read()
    assert "'/tf'" not in source
    assert '"/tf"' not in source
    assert 'enable_rviz' in source
    assert 'IfCondition(enable_rviz)' in source


def test_nav2_launch_uses_jazzy_set_remap():
    path = os.path.join(LAUNCH_DIR, 'nav2.launch.py')
    with open(path, 'r') as handle:
        source = handle.read()
    assert 'from launch_ros.actions import SetRemap' in source
    assert 'from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetRemap' not in source


def test_nav2_params_use_jazzy_dwb_plugin_namespace():
    path = os.path.join(SRC_ROOT, 'tondo_bringup', 'config', 'nav2_params.yaml')
    with open(path, 'r') as handle:
        source = handle.read()
    assert 'plugin: dwb_core::DWBLocalPlanner' in source
    assert 'plugin: dwb_local_planner::DWBLocalPlanner' not in source


def test_nav2_params_use_jazzy_obstacle_critic():
    path = os.path.join(SRC_ROOT, 'tondo_bringup', 'config', 'nav2_params.yaml')
    with open(path, 'r') as handle:
        source = handle.read()
    assert 'BaseObstacle' in source
    assert 'BaseObstacle.scale: 32.0' in source
    assert 'ObstacleDist' not in source


def test_nav2_params_do_not_load_removed_recovery_behavior():
    path = os.path.join(SRC_ROOT, 'tondo_bringup', 'config', 'nav2_params.yaml')
    with open(path, 'r') as handle:
        source = handle.read()
    assert 'behavior_plugins: [spin, backup, drive_on_heading, wait]' in source
    assert 'recovery:\n      plugin: nav2_recovery::RecoveryNode' not in source


def test_nav2_cmd_vel_wiring_passes_through_collision_monitor():
    with open(os.path.join(LAUNCH_DIR, 'nav2.launch.py'), 'r') as handle:
        launch = handle.read()
    assert "SetRemap(src='/cmd_vel', dst='/cmd_vel_nav')" in launch
    monitor = _load_yaml('nav2_params.yaml')['collision_monitor']['ros__parameters']
    assert monitor['cmd_vel_in_topic'] == '/cmd_vel_smoothed'
    assert monitor['cmd_vel_out_topic'] == '/cmd_vel/nav'
    assert monitor['observation_sources'] == ['scan']
    assert monitor['scan']['topic'] == '/scan'


def test_nav2_params_use_builtin_bt_plugins_by_default():
    params = _load_yaml('nav2_params.yaml')['bt_navigator']['ros__parameters']
    assert 'plugin_lib_names' not in params


def test_nav2_params_configure_standard_docking_plugin():
    params = _load_yaml('nav2_params.yaml')['docking_server']['ros__parameters']
    assert params['dock_plugins'] == ['simple_charging_dock']
    assert params['simple_charging_dock']['plugin'] == 'opennav_docking::SimpleChargingDock'
