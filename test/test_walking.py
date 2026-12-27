"""The robots walk in MuJoCo with the policies, parameters and buttons of this package."""
import numpy as np
from legged_simulation.simulated_robot import SimulatedRobot

# The distances and angles are measured, as the robots do not go exactly as far as the sticks ask for. A scale in joy.yaml that is wrong by
# a quarter leaves these limits, the one for steps to the left if it is wrong by half.


def test_the_g1_follows_the_sticks_and_goes_limp():
    with SimulatedRobot('unitree_bringup', 'unitree_description', robot_type='g1') as robot:
        robot.at(3.0).press('R1', 'A')
        robot.at(4.0).stick(forward=0.5)
        robot.at(8.0).stick(turn=0.4)
        np.testing.assert_allclose(robot.moved(since=4.0), [1.8, 0, 0], atol=0.2)  # ahead, left [m], turned [rad]
        robot.at(11.0).stick(left=0.5)
        np.testing.assert_allclose(robot.moved(since=8.0), [0.3, 0, 2.1], atol=0.2)
        robot.at(14.0).press('B')
        np.testing.assert_allclose(robot.moved(since=11.0), [-0.1, 0.6, 0.6], atol=0.2)
        assert robot.stands(since=0.0)
        robot.at(14.1)
        assert robot.active == {'state_estimator'} and robot.limp


def test_after_a_broken_sensor_the_g1_is_limp_until_standby_is_chosen():
    with SimulatedRobot('unitree_bringup', 'unitree_description', robot_type='g1') as robot:
        robot.at(3.0).press('R1', 'A')
        robot.at(4.0).break_sensor('left_knee_joint', until=4.1)
        robot.at(4.1)
        assert robot.active == set() and robot.limp
        robot.press('R1', 'A')
        robot.at(4.2)
        assert robot.active == set() and robot.limp
        robot.press('L1', 'A')
        robot.at(4.3)
        assert robot.active == {'state_estimator', 'standby_controller'}


def test_the_go1_walks():
    with SimulatedRobot('unitree_bringup', 'unitree_description', robot_type='go1') as robot:
        robot.at(0.1).press('R1', 'A')
        robot.at(2.0).stick(forward=0.5)
        robot.at(6.0).stick(turn=0.2)
        np.testing.assert_allclose(robot.moved(since=2.0), [3.0, 0, 0], atol=0.2)
        robot.at(8.0)
        np.testing.assert_allclose(robot.moved(since=6.0), [0.2, 0, 2.4], atol=0.2)
        assert robot.stands(since=1.0)  # it drops from the pose of the MJCF at first


def test_the_same_events_give_the_same_numbers():
    def walk():
        with SimulatedRobot('unitree_bringup', 'unitree_description', robot_type='g1') as robot:
            robot.at(1.0).press('R1', 'A')
            robot.at(2.0).stick(forward=0.5)
            return np.array(robot.at(4.0).rows)
    np.testing.assert_array_equal(walk(), walk())
