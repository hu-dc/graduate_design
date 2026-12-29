from math import isfinite
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


IDENTITY = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]


def transform(parameters, name):
    entry = parameters[name]
    position = [float(value) for value in entry['xyz_m']]
    rotation = [float(value) for value in entry['rotation_row_major']]
    if len(position) != 3 or len(rotation) != 9 or not all(map(isfinite, position + rotation)):
        raise ValueError(f'{name} requires 3 finite translation values and 9 rotation values')
    a, b, c, d, e, f, g, h, i = rotation
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(det - 1.0) > 1e-5 or any(
        abs(sum(rotation[3 * row + k] * rotation[3 * col + k] for k in range(3))
            - IDENTITY[3 * row + col]) > 1e-5
        for row in range(3) for col in range(3)
    ):
        raise ValueError(f'{name} requires an orthonormal, right-handed rotation')
    return position, rotation


def start_nodes(context):
    model_enabled = IfCondition(LaunchConfiguration('model')).evaluate(context)
    filter_enabled = IfCondition(LaunchConfiguration('self_filter')).evaluate(context)
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    input_cloud = LaunchConfiguration('lidar_topic')
    imu_topic = '/go2_fastlio2/imu'
    joint_topic = '/go2_fastlio2/joint_states'
    filtered_cloud = '/go2_fastlio2/cloud_self_filtered'
    imu_frame = 'go2_fastlio2/imu'
    params_file = Path(LaunchConfiguration('sensor_params').perform(context))
    sensors = yaml.safe_load(params_file.read_text())['transforms']
    lidar_xyz, lidar_rotation = transform(sensors, 'T_base_lidar')
    imu_xyz, imu_rotation = transform(sensors, 'T_base_body_imu')
    if imu_rotation != IDENTITY:
        raise ValueError('Go2 base and body IMU axes must be aligned')
    # With aligned base/IMU axes, only the lever arm changes in T_body_imu_lidar.
    imu_from_lidar_xyz = [lidar - imu for lidar, imu in zip(lidar_xyz, imu_xyz)]
    robot_description = None
    if model_enabled or filter_enabled:
        urdf_path = get_package_share_path('go2_description') / 'urdf/go2_description.urdf'
        robot_description = ParameterValue(urdf_path.read_text(), value_type=str)
    nodes = [
        Node(
            package='go2_fastlio2_bringup',
            executable='lowstate_to_imu',
            namespace='go2_fastlio2',
            output='screen',
            parameters=[{
                'input_topic': LaunchConfiguration('lowstate_topic'),
                'sync_topic': LaunchConfiguration('lidar_imu_topic'),
                'out_topic': imu_topic,
                'frame_id': imu_frame,
                'joint_states_topic': joint_topic if model_enabled or filter_enabled else '',
            }],
        ),
        Node(
            package='fast_lio',
            executable='fastlio_mapping',
            namespace='go2_fastlio2',
            output='screen',
            parameters=[
                LaunchConfiguration('config'),
                {
                    'use_sim_time': sim_time,
                    'common.lid_topic': filtered_cloud if filter_enabled else input_cloud,
                    'common.imu_topic': imu_topic,
                    'mapping.extrinsic_T': imu_from_lidar_xyz,
                    'mapping.extrinsic_R': lidar_rotation,
                    'frames.imu': imu_frame,
                    'frames.base': 'go2_fastlio2/base' if model_enabled else '',
                    'frames.base_to_imu_translation': imu_xyz,
                    'map_file_path': LaunchConfiguration('map_file'),
                },
            ],
            remappings=[
                ('/Odometry', 'odometry'),
                ('/cloud_registered', 'cloud_registered'),
                ('/cloud_registered_body', 'cloud_body'),
                ('/cloud_effected', 'cloud_effected'),
                ('/Laser_map', 'map'),
                ('/path', 'path'),
            ],
        ),
    ]
    if filter_enabled:
        nodes.append(Node(
            package='go2_fastlio2_bringup',
            executable='self_filter',
            namespace='go2_fastlio2',
            output='screen',
            parameters=[
                LaunchConfiguration('self_filter_params'),
                {
                    'use_sim_time': sim_time,
                    'input_cloud': input_cloud,
                    'lidar_frame': LaunchConfiguration('lidar_frame'),
                    'joint_states_topic': joint_topic,
                    'base_from_lidar_xyz': lidar_xyz,
                    'base_from_lidar_rotation': lidar_rotation,
                    'robot_description': robot_description,
                },
            ],
        ))
    if model_enabled:
        nodes.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace='go2_fastlio2',
            parameters=[{
                'use_sim_time': sim_time,
                'robot_description': robot_description,
                'frame_prefix': 'go2_fastlio2/',
            }],
            remappings=[('joint_states', joint_topic)],
        ))
    return nodes


def generate_launch_description():
    bringup = get_package_share_path('go2_fastlio2_bringup')
    fast_lio = get_package_share_path('fast_lio')
    return LaunchDescription([
        DeclareLaunchArgument('lidar_topic', default_value='/utlidar/cloud'),
        DeclareLaunchArgument('lidar_frame', default_value='utlidar_lidar'),
        DeclareLaunchArgument('lidar_imu_topic', default_value='/utlidar/imu'),
        DeclareLaunchArgument('lowstate_topic', default_value='/lowstate'),
        DeclareLaunchArgument('config', default_value=str(fast_lio / 'config/go2_l1.yaml')),
        DeclareLaunchArgument('sensor_params', default_value=str(bringup / 'params/sensors.yaml')),
        DeclareLaunchArgument('self_filter_params', default_value=str(bringup / 'params/self_filter.yaml')),
        DeclareLaunchArgument('self_filter', default_value='true', description='Remove points inside the Go2 body envelope'),
        DeclareLaunchArgument('map_file', default_value=str(Path.home() / 'go2_fastlio2_map.pcd')),
        DeclareLaunchArgument('model', default_value='true', description='Publish the Go2 URDF and joint TFs'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=start_nodes),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(bringup / 'rviz/go2.rviz')],
            parameters=[{
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
