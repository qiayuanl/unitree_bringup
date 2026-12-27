"""real.launch.py and mujoco.launch.py evaluate for every robot. No process is started."""
import pytest
from legged_bringup.dry_run import buttons, dry_run_file

ROBOTS = pytest.mark.parametrize('robot_type', ['g1', 'go1', 'go2'])


@ROBOTS
@pytest.mark.parametrize('name, host, active', [
    ('real.launch.py', 'ros2_control_node', 'standby_controller'),
    ('mujoco.launch.py', 'mujoco_sim', 'walking_controller')])
def test_a_robot_starts_with_its_controller(name, host, active, robot_type):
    processes = dry_run_file('unitree_bringup', name, robot_type=robot_type)
    assert host in [process.name for process in processes]
    start, = (process for process in processes if '--activate-as-group' in process.arguments)
    assert start.arguments[:3] == ['state_estimator', active, '--activate-as-group']
    assert 'type' in start.parameters[active]


@ROBOTS
def test_only_r1_a_walks_and_b_stops(robot_type):
    runs = buttons(dry_run_file('unitree_bringup', 'real.launch.py', robot_type=robot_type))
    assert [pressed for pressed, run in runs.items() if 'walking_controller' in run] == [(5, 0)]
    assert runs[1,] == []


def test_the_network_interface_and_the_zero_offsets_reach_the_driver(tmp_path):
    offsets = tmp_path / 'offsets.yaml'
    offsets.write_text('joint_offsets: {left_elbow_joint: 0.05}')
    processes = dry_run_file('unitree_bringup', 'real.launch.py', network_interface='eth7', joint_offsets_file=offsets)
    urdf, = (process.parameters['/**']['robot_description'] for process in processes
             if process.name == 'ros2_control_node')
    assert '<param name="network_interface">eth7</param>' in urdf
    assert '<param name="offset">0.05</param>' in urdf
