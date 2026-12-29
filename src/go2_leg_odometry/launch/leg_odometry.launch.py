from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_urdf = PathJoinSubstitution(
        [FindPackageShare('go2_description'), 'urdf', 'go2_description.urdf'])
    default_config = PathJoinSubstitution(
        [FindPackageShare('go2_leg_odometry'), 'config', 'leg_odometry.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('input', default_value='lowstate', choices=['lowstate', 'gazebo']),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('urdf_path', default_value=default_urdf),
        DeclareLaunchArgument('config', default_value=default_config),
        Node(
            package='go2_leg_odometry', executable='leg_odometry_node',
            name='go2_leg_odometry', output='screen',
            parameters=[LaunchConfiguration('config'), {
                'input': LaunchConfiguration('input'),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'urdf_path': LaunchConfiguration('urdf_path'),
            }],
        ),
    ])
