import importlib.util
from pathlib import Path

import pytest

pytest.importorskip('launch_ros')

LAUNCH_FILE = Path(__file__).resolve().parents[1] / 'launch' / 'trial_localisation.launch.py'
spec = importlib.util.spec_from_file_location('trial_localisation_launch', LAUNCH_FILE)
trial = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trial)


def options(**overrides):
    values = {
        'map': '/maps/group7_final.yaml',
        'params_file': '/config/pf_params.yaml',
        'slam_params_file': '/config/slam_localisation.yaml',
        'pose_graph': '/maps/group7_graph',
        'initial_pose_x': '0.0',
        'initial_pose_y': '0.0',
        'initial_pose_yaw': '0.0',
        'use_sim_time': True,
        'observers': True,
    }
    values.update(overrides)
    return values


def publishers(specs):
    return [spec['name'] for spec in specs if spec['publishes_map_to_odom']]


def names(specs):
    return [spec['name'] for spec in specs]


def parameters_of(specs, name):
    spec = next(s for s in specs if s['name'] == name)
    merged = {}
    for item in spec['parameters']:
        if isinstance(item, dict):
            merged.update(item)
    return merged


@pytest.mark.parametrize('arm', trial.ARMS)
@pytest.mark.parametrize('observers', [True, False])
def test_every_arm_has_exactly_one_map_to_odom_publisher(arm, observers):
    specs = trial.arm_specs(arm, options(observers=observers))
    assert len(publishers(specs)) == 1


def test_pf_arm_publishes_from_the_particle_filter_and_serves_the_saved_map():
    specs = trial.arm_specs('pf', options())
    assert publishers(specs) == ['particle_filter_node']
    assert 'trial_map_server' in names(specs)
    assert 'slam_toolbox' not in names(specs)
    assert parameters_of(specs, 'particle_filter_node')['publish_map_to_odom'] is True
    assert parameters_of(specs, 'pose_odom_node')['publish_map_to_odom'] is False


def test_odom_arm_publishes_a_fixed_transform_and_the_pf_only_observes():
    specs = trial.arm_specs('odom', options())
    assert publishers(specs) == ['pose_odom_node']
    assert 'trial_map_server' in names(specs)
    assert parameters_of(specs, 'pose_odom_node')['publish_map_to_odom'] is True
    assert parameters_of(specs, 'particle_filter_node')['publish_map_to_odom'] is False


def test_slam_localisation_arm_has_no_map_server_and_no_other_publisher():
    specs = trial.arm_specs('slam_localisation', options())
    assert publishers(specs) == ['slam_toolbox']
    assert 'trial_map_server' not in names(specs)
    assert parameters_of(specs, 'particle_filter_node')['publish_map_to_odom'] is False
    assert parameters_of(specs, 'pose_odom_node')['publish_map_to_odom'] is False


def test_slam_localisation_loads_the_pose_graph_at_the_start_pose():
    specs = trial.arm_specs('slam_localisation', options(
        initial_pose_x='1.0', initial_pose_y='-2.0', initial_pose_yaw='0.5'))
    params = parameters_of(specs, 'slam_toolbox')
    assert params['map_file_name'] == '/maps/group7_graph'
    assert params['map_start_pose'] == [1.0, -2.0, 0.5]


def test_observers_can_be_turned_off():
    specs = trial.arm_specs('pf', options(observers=False))
    assert names(specs) == ['trial_map_server', 'lifecycle_manager_trial_map',
                            'particle_filter_node']


def test_start_pose_is_passed_to_the_estimators():
    specs = trial.arm_specs('pf', options(
        initial_pose_x='1.5', initial_pose_y='2.0', initial_pose_yaw='0.5'))
    for name in ('particle_filter_node', 'pose_odom_node'):
        params = parameters_of(specs, name)
        assert (params['initial_pose_x'], params['initial_pose_y'],
                params['initial_pose_yaw']) == (1.5, 2.0, 0.5)
    assert parameters_of(specs, 'particle_filter_node')['init_mode'] == 'pose'


def test_map_server_uses_the_requested_map_and_is_activated():
    specs = trial.arm_specs('pf', options(map='/maps/other.yaml'))
    assert parameters_of(specs, 'trial_map_server')['yaml_filename'] == '/maps/other.yaml'
    manager = parameters_of(specs, 'lifecycle_manager_trial_map')
    assert manager['autostart'] is True
    assert manager['node_names'] == ['trial_map_server']


def test_unknown_arm_is_rejected():
    with pytest.raises(ValueError):
        trial.arm_specs('amcl', options())


def test_slam_localisation_without_a_pose_graph_is_rejected():
    with pytest.raises(ValueError):
        trial.arm_specs('slam_localisation', options(pose_graph=''))


@pytest.mark.parametrize('bad', ['nan', 'inf'])
def test_non_finite_start_pose_is_rejected(bad):
    with pytest.raises(ValueError):
        trial.arm_specs('pf', options(initial_pose_x=bad))


@pytest.mark.parametrize('arm', trial.ARMS)
def test_every_arm_builds_launch_actions(arm):
    specs = trial.arm_specs(arm, options())
    for spec in specs:
        assert trial._to_actions(spec)
