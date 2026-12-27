from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from legged_bringup.bringup import PathArgument, bringup


def generate_launch_description():
    policy = [FindPackageShare('unitree_bringup'), '/config/', LaunchConfiguration('robot_type'), '/policy.onnx']
    # Nothing holds a simulated robot up, so MuJoCo starts in the policy
    return bringup('unitree_bringup', 'unitree_description', simulation=True, active=['walking_controller'], actions=[
        PathArgument('policy_path', default_value=policy, description='ONNX policy of walking_controller'),
        # Refused, as launch ignores unknown arguments: an old command line would run the default policy
        DeclareLaunchArgument('wandb_path', default_value='', choices=[''], description='Gone, see policy_path'),
    ])
