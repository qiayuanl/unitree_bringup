# What the launch files start on each robot, and what the buttons run then. No process is started.
import pytest
from legged_bringup.dry_run import buttons, controllers, dry_run_file

# R1 + A, L1 + A, B, left stick, Select
G1_GO2 = {(5, 0): ['walking_controller'], (4, 0): ['state_estimator', 'standby_controller'], (1,): [], (9,): [], (6,): []}
# R1 + A, L1 + A, R1 + X, B
GO1 = {(5, 0): ['walking_controller'], (4, 0): ['state_estimator', 'getup_controller'], (5, 2): ['handstand_controller'], (1,): []}


@pytest.mark.parametrize('robot_type, expected', [('g1', G1_GO2), ('go2', G1_GO2), ('go1', GO1)])
def test_a_robot_stands_until_a_button_runs_its_own_policy(robot_type, expected):
    processes = dry_run_file('unitree_bringup', 'real.launch.py', robot_type=robot_type)
    running, parameters = controllers(processes)
    assert running == ['state_estimator', 'standby_controller']
    assert buttons(processes) == expected
    assert parameters['walking_controller']['policy']['path'].endswith(f'/{robot_type}/policy.onnx')
    assert 'mujoco_sim' in [p.name for p in dry_run_file('unitree_bringup', 'mujoco.launch.py', robot_type=robot_type)]


def test_the_zero_offsets_reach_the_urdf(tmp_path):
    (tmp_path / 'offsets.yaml').write_text('joint_offsets: {left_elbow_joint: 0.05}')
    assert '"offset">0.05<' in str(dry_run_file('unitree_bringup', 'real.launch.py', joint_offsets_file=tmp_path / 'offsets.yaml'))
