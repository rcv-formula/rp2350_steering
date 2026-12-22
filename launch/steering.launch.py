from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port', default_value='auto',
            description='RP2350-Zero USB CDC port or auto for one connected Pico CDC port',
        ),
        DeclareLaunchArgument('vesc_config', default_value=PathJoinSubstitution([
            FindPackageShare('f1tenth_stack'), 'config', 'vesc.yaml',
        ])),
        DeclareLaunchArgument('steering_config', default_value=PathJoinSubstitution([
            FindPackageShare('rp2350_steering'), 'config', 'steering.yaml',
        ])),
        Node(
            package='rp2350_steering',
            executable='steering_node',
            output='screen',
            parameters=[
                LaunchConfiguration('steering_config'),
                LaunchConfiguration('vesc_config'),
                {'serial_port': ParameterValue(LaunchConfiguration('serial_port'), value_type=str)},
            ],
        ),
    ])
