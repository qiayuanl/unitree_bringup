from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = [FindPackageShare('unitree_bringup'), '/config/g1/']
    return LaunchDescription([
        DeclareLaunchArgument('livox_config', default_value=[*config, 'MID360_config.json'],
                              description='JSON configuration file of the Livox driver'),
        DeclareLaunchArgument('glim_config', default_value=[*config, 'glim'],
                              description='Configuration folder of GLIM'),
        ComposableNodeContainer(
            name='ComponentManager', namespace='', package='rclcpp_components', executable='component_container',
            output='screen', emulate_tty=True, composable_node_descriptions=[
                ComposableNode(package='livox_ros_driver2', plugin='livox_ros::DriverNode', name='livox_driver',
                               parameters=[{'user_config_path': LaunchConfiguration('livox_config')}]),
                ComposableNode(package='glim_ros', plugin='glim::GlimROS', name='glim',
                               parameters=[{'config_path': LaunchConfiguration('glim_config')}]),
            ]),
    ])
