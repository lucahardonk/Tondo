"""Allinea i valori geometrici/cinematici di robot.launch.py con docker/compose.yaml.

I test non importano ROS 2: parsano il launch file via AST e il comando di
Compose via shlex, cosi' girano anche in un container senza installato il workspace.
"""

import ast
import os
import shlex

import pytest
import yaml

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
SRC_ROOT = os.path.abspath(os.path.join(PKG_ROOT, '..'))
LAUNCH_PATH = os.path.join(PKG_ROOT, 'launch', 'robot.launch.py')
REPO_ROOT = os.path.abspath(os.path.join(SRC_ROOT, '..', '..'))
COMPOSE_CANDIDATES = [
    os.path.join(REPO_ROOT, 'docker', 'compose.yaml'),
    # Il workspace colcon contiene solo ros2_ws/src: cerca compose.yaml anche
    # nel repository montato (test standalone) o in una copia locale.
    os.path.join(os.path.dirname(__file__), '..', '..', '..', '..', 'docker', 'compose.yaml'),
    os.environ.get('TONDO_COMPOSE_FILE', ''),
]
COMPOSE_PATH = next((p for p in COMPOSE_CANDIDATES if p and os.path.isfile(p)),
                    COMPOSE_CANDIDATES[0])

# Valori misurati sui ruote del robot (wheel_radius, wheel_separation in m).
WHEEL_RADIUS = 0.1155  # calibrated 2027-01-02: 2.00 m driven, 1.905 m with 0.11
WHEEL_SEPARATION = 0.41
# ODrive firmware 0.5.x reporta giri (turns), non conteggi: 1 giro per rivoluzione.
COUNTS_PER_REV = 1.0
MAX_WHEEL_VELOCITY = 5.0


def _launch_defaults():
    """Mappa nome argomento -> default, letta dall'AST del launch file."""
    with open(LAUNCH_PATH, 'r') as handle:
        tree = ast.parse(handle.read())
    defaults = {}
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        name = func.attr if isinstance(func, ast.Attribute) else getattr(func, 'id', '')
        if name != 'DeclareLaunchArgument' or not node.args:
            continue
        arg = node.args[0]
        if not isinstance(arg, ast.Constant):
            continue
        for keyword in node.keywords:
            if keyword.arg == 'default_value' and isinstance(keyword.value, ast.Constant):
                defaults[arg.value] = keyword.value.value
    return defaults


def _compose_params(service):
    """Parametri '-p nome:=valore' del comando Compose di un servizio."""
    with open(COMPOSE_PATH, 'r') as handle:
        compose = yaml.safe_load(handle)
    command = compose['services'][service]['command']
    tokens = shlex.split(command)
    params = {}
    for index, token in enumerate(tokens):
        if token == '-p':
            name, _, value = tokens[index + 1].partition(':=')
            params[name] = value
    return params


def _as_float(value):
    return float(value)


def test_launch_defaults_match_measured_wheels():
    defaults = _launch_defaults()
    assert _as_float(defaults['wheel_radius']) == pytest.approx(WHEEL_RADIUS)
    assert _as_float(defaults['wheel_separation']) == pytest.approx(WHEEL_SEPARATION)
    assert _as_float(defaults['counts_per_rev']) == pytest.approx(COUNTS_PER_REV)
    assert _as_float(defaults['max_wheel_velocity']) == pytest.approx(MAX_WHEEL_VELOCITY)


def test_compose_matches_measured_wheels():
    odrive = _compose_params('odrive')
    diff_drive = _compose_params('diff_drive')
    assert _as_float(odrive['wheel_radius']) == pytest.approx(WHEEL_RADIUS)
    assert _as_float(odrive['counts_per_rev']) == pytest.approx(COUNTS_PER_REV)
    assert _as_float(odrive['max_wheel_velocity']) == pytest.approx(MAX_WHEEL_VELOCITY)
    assert _as_float(diff_drive['wheel_radius']) == pytest.approx(WHEEL_RADIUS)
    assert _as_float(diff_drive['wheel_separation']) == pytest.approx(WHEEL_SEPARATION)


def test_launch_and_compose_agree():
    defaults = _launch_defaults()
    odrive = _compose_params('odrive')
    diff_drive = _compose_params('diff_drive')
    for name in ('wheel_radius', 'counts_per_rev', 'max_wheel_velocity'):
        assert _as_float(defaults[name]) == pytest.approx(_as_float(odrive[name])), name
    assert _as_float(defaults['wheel_radius']) == pytest.approx(
        _as_float(diff_drive['wheel_radius'])
    )
    assert _as_float(defaults['wheel_separation']) == pytest.approx(
        _as_float(diff_drive['wheel_separation'])
    )


def test_launch_passes_values_to_both_nodes():
    with open(LAUNCH_PATH, 'r') as handle:
        source = handle.read()
    # Le variabili LaunchConfiguration devono essere usate nei parametri dei nodi.
    assert "'counts_per_rev': counts_per_rev" in source
    assert "'max_wheel_velocity': max_wheel_velocity" in source
    assert "'wheel_radius': wheel_radius" in source
    assert "'wheel_separation': wheel_separation" in source


def test_node_defaults_match_launch_defaults():
    defaults = _launch_defaults()
    checks = {
        os.path.join(SRC_ROOT, 'diff_drive_bridge', 'diff_drive_bridge',
                     'diff_drive_bridge.py'): ['wheel_radius', 'wheel_separation'],
        os.path.join(SRC_ROOT, 'odrive_pkg', 'odrive_pkg',
                     'odrive_vel_control_node.py'): ['wheel_radius'],
    }
    for path, names in checks.items():
        with open(path, 'r') as handle:
            tree = ast.parse(handle.read())
        node_defaults = {}
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call) or not node.args:
                continue
            func = node.func
            name = func.attr if isinstance(func, ast.Attribute) else getattr(func, 'id', '')
            if name != 'declare_parameter' or not isinstance(node.args[0], ast.Constant):
                continue
            if node.args[0].value in names and isinstance(node.args[1], ast.Constant):
                node_defaults[node.args[0].value] = node.args[1].value
        for param in names:
            assert _as_float(node_defaults[param]) == pytest.approx(
                _as_float(defaults[param])
            ), '%s: %s' % (path, param)
