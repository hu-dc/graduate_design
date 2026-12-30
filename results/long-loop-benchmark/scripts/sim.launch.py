import math
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler, Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


BASE_HEIGHT = '0.348'
STANDING_ANGLES = {'hip': 0.0, 'thigh': 0.7, 'calf': -1.4}
SPAWN_ARGS = {'spawn_x': '0.0', 'spawn_y': '0.0', 'spawn_z': BASE_HEIGHT, 'spawn_yaw': '0.0'}


def add(parent, tag, value):
    ET.SubElement(parent, tag).text = str(value)


def orientation_rpy(transform):
    rotation = transform['rotation_row_major']
    return [
        math.atan2(rotation[7], rotation[8]),
        math.atan2(-rotation[6], math.hypot(rotation[0], rotation[3])),
        math.atan2(rotation[3], rotation[0]),
    ]


def pose_text(transform):
    return ' '.join(str(value) for value in transform['xyz_m'] + orientation_rpy(transform))


def add_imu_noise(sensor, gyro_noise, accel_noise):
    imu = ET.SubElement(sensor, 'imu')
    for measurement, stddev in [('angular_velocity', gyro_noise),
                                ('linear_acceleration', accel_noise)]:
        axes = ET.SubElement(imu, measurement)
        for axis in 'xyz':
            noise = ET.SubElement(ET.SubElement(axes, axis), 'noise', type='gaussian')
            add(noise, 'mean', 0.0)
            add(noise, 'stddev', stddev)


def add_imu(base_gazebo, name, frame, topic, transform, rate, gyro_noise, accel_noise):
    sensor = ET.SubElement(base_gazebo, 'sensor', name=name, type='imu')
    add(sensor, 'pose', pose_text(transform))
    add(sensor, 'always_on', 'true')
    add(sensor, 'update_rate', rate)

    plugin = ET.SubElement(sensor, 'plugin', name=name, filename=str(Path.home()/'go2_slam_research/week21/build/libimu.so'))
    add(ET.SubElement(plugin, 'ros'), 'remapping', f'~/out:={topic}')
    add(plugin, 'frame_name', frame)
    add(plugin, 'initial_orientation_as_reference', 'false')


def add_guide_hardware(robot, plugins, controller_config):
    control = ET.SubElement(robot, 'ros2_control', name='Go2GazeboSystem', type='system')
    add(ET.SubElement(control, 'hardware'), 'plugin', 'gazebo_ros2_control/GazeboSystem')
    for leg in ('FR', 'FL', 'RR', 'RL'):
        for name, initial in [('hip', 0.0), ('thigh', 1.3), ('calf', -2.4)]:
            joint = ET.SubElement(control, 'joint', name=f'{leg}_{name}_joint')
            ET.SubElement(joint, 'command_interface', name='effort')
            position = ET.SubElement(joint, 'state_interface', name='position')
            ET.SubElement(position, 'param', name='initial_value').text = str(initial)
            ET.SubElement(joint, 'state_interface', name='velocity')
            ET.SubElement(joint, 'state_interface', name='effort')
    sensor = ET.SubElement(control, 'sensor', name='imu_sensor')
    for name, components in [('orientation', 'xyzw'), ('angular_velocity', 'xyz'),
                             ('linear_acceleration', 'xyz')]:
        for component in components:
            ET.SubElement(sensor, 'state_interface', name=f'{name}.{component}')
    plugin = ET.SubElement(
        plugins, 'plugin', name='gazebo_ros2_control', filename='libgazebo_ros2_control.so')
    add(plugin, 'parameters', controller_config)


def configure_dynamics(context, robot, calibration, package_share):
    controller = LaunchConfiguration('controller').perform(context)
    guide = controller == 'guide'
    base_gazebo = ET.SubElement(robot, 'gazebo', reference='base')
    l1_imu = calibration['derived_transforms']['T_base_l1_imu']
    ET.SubElement(robot, 'link', name='l1_imu')
    joint = ET.SubElement(robot, 'joint', name='l1_imu_joint', type='fixed')
    ET.SubElement(joint, 'parent', link='base')
    ET.SubElement(joint, 'child', link='l1_imu')
    ET.SubElement(
        joint, 'origin', xyz=' '.join(map(str, l1_imu['xyz_m'])),
        rpy=' '.join(map(str, orientation_rpy(l1_imu))))
    sensors = calibration['transforms']
    add_imu(base_gazebo, 'imu_sensor' if guide else 'go2_body_imu', 'imu', '/sim/body_imu',
            sensors['T_base_body_imu'], 500, 0.003, 0.035)
    add_imu(base_gazebo, 'go2_l1_imu', 'l1_imu', '/utlidar/imu',
            l1_imu, 250, 0.003, 0.025)

    for leg in ('FL', 'FR', 'RL', 'RR'):
        add(ET.SubElement(robot, 'gazebo', reference=f'{leg}_foot_joint'),
            'preserveFixedJoint', 'true')
        contact = ET.SubElement(robot, 'gazebo', reference=f'{leg}_foot')
        for key, value in [('mu1', 0.85), ('mu2', 0.85), ('kp', 190000),
                           ('kd', 35), ('maxVel', 0.6), ('minDepth', 0.0008)]:
            add(contact, key, value)

    plugins = ET.SubElement(robot, 'gazebo')
    dynamics = ET.SubElement(plugins, 'plugin', name='go2_dynamics', filename=str(Path.home()/'go2_slam_research/week21/build/libgo2_dynamics.so'))
    if guide:
        add(dynamics, 'telemetry_only', 'true')
        add_guide_hardware(robot, plugins, package_share / 'config' / 'guide_controllers.yaml')
    elif controller == 'champ':
        add(dynamics, 'champ_joint_topic', '/champ/joint_commands')
    else:
        velocity_topic = LaunchConfiguration('cmd_vel_topic').perform(context)
        if velocity_topic != '/sim/cmd_vel':
            add(ET.SubElement(dynamics, 'ros'), 'remapping', f'/sim/cmd_vel:={velocity_topic}')
        model_name = LaunchConfiguration('policy').perform(context)
        config_name = LaunchConfiguration('policy_config').perform(context)
        if model_name:
            model = Path(model_name).expanduser().resolve()
            config = (Path(config_name).expanduser().resolve() if config_name else
                      model.parent.parent / 'params' / 'deploy.yaml')
            if not model.is_file():
                raise FileNotFoundError(f'Go2 ONNX policy file was not found at {model}')
            if not config.is_file():
                raise FileNotFoundError(f'Go2 policy deploy.yaml was not found at {config}')
            add(dynamics, 'policy', model)
            add(dynamics, 'policy_config', config)
        elif config_name:
            raise ValueError('policy_config requires policy to point to a Go2 ONNX file.')
    lidar = ET.SubElement(plugins, 'plugin', name='go2_l1', filename=str(Path.home()/'go2_slam_research/week21/build/libgo2_l1.so'))
    add(lidar, 'lidar_pose', pose_text(sensors['T_base_lidar']))


def make_robot_description(context, package_share, camera, calibration):
    model_share = Path(get_package_share_directory('go2_description'))
    robot = ET.parse(model_share / 'urdf' / 'go2_description.urdf').getroot()

    mount = camera.find("joint[@name='camera_joint']/origin")
    for attribute in ('xyz', 'rpy'):
        argument = f'camera_{attribute}'
        components = LaunchConfiguration(argument).perform(context).split()
        if len(components) != 3 or not all(math.isfinite(float(v)) for v in components):
            raise ValueError(f'{argument} must contain three finite numbers')
        mount.set(attribute, ' '.join(components))

    if calibration:
        configure_dynamics(context, robot, calibration, package_share)
        frame_rate = LaunchConfiguration('camera_rate').perform(context)
        for name in ('d435i_color', 'd435i_depth'):
            camera.find(f".//sensor[@name='{name}']/update_rate").text = frame_rate
        for g in camera.findall("gazebo"):
            for a in g.findall("sensor"):
                g.remove(a)
    else:
        for leg in ('FL', 'FR', 'RL', 'RR'):
            for name, angle in STANDING_ANGLES.items():
                joint = robot.find(f"joint[@name='{leg}_{name}_joint']")
                joint.set('type', 'fixed')
                joint.find('origin').set('rpy', f'0 {angle} 0')
                joint.remove(joint.find('axis'))
                joint.remove(joint.find('limit'))
        add(ET.SubElement(robot, 'gazebo'), 'static', 'true')
    robot.extend(camera)

    # Gazebo Classic can resolve the file URIs without a model search path.
    for mesh in robot.iter('mesh'):
        package, relative_path = mesh.attrib['filename'].removeprefix('package://').split('/', 1)
        share = package_share if package == 'go2_gazebo' else model_share
        mesh.set('filename', (share / relative_path).as_uri())
    return ET.tostring(robot, encoding='unicode')


def launch_slam(bringup, calibration, robot_description):
    fast_lio = Path(get_package_share_directory('fast_lio'))
    lidar = calibration['transforms']['T_base_lidar']
    body_imu = calibration['transforms']['T_base_body_imu']
    extrinsic = calibration['derived_transforms']['T_body_imu_lidar']
    return [
        Node(
            package='go2_fastlio2_bringup', executable='self_filter',
            namespace='go2_fastlio2', output='screen',
            parameters=[str(bringup / 'params' / 'self_filter.yaml'), {
                'use_sim_time': True,
                'input_cloud': '/utlidar/cloud',
                'joint_states_topic': '/sim/joint_states',
                'lidar_frame': 'radar',
                'base_from_lidar_xyz': lidar['xyz_m'],
                'base_from_lidar_rotation': lidar['rotation_row_major'],
                'robot_description': robot_description,
            }],
        ),
        Node(
            package='fast_lio', executable='fastlio_mapping',
            namespace='go2_fastlio2', output='screen',
            parameters=[str(fast_lio / 'config' / 'go2_l1.yaml'), {
                'use_sim_time': True,
                'common.lid_topic': '/go2_fastlio2/cloud_self_filtered',
                'common.imu_topic': '/sim/body_imu',
                'mapping.extrinsic_T': extrinsic['xyz_m'],
                'mapping.extrinsic_R': extrinsic['rotation_row_major'],
                'frames.imu': 'imu',
                'frames.base': 'base',
                'frames.base_to_imu_translation': body_imu['xyz_m'],
                'pcd_save.pcd_save_en': False,
                'publish.map_en': False,
                'publish.path_en': False,
            }],
            remappings=[
                ('/Odometry', 'odometry'), ('/cloud_registered', 'cloud_registered'),
                ('/cloud_registered_body', 'cloud_body'), ('/cloud_effected', 'cloud_effected'),
                ('/Laser_map', 'map'), ('/path', 'path'),
            ],
        ),
    ]


def launch_robot(context, package_share, camera):
    driving = IfCondition(LaunchConfiguration('drive')).evaluate(context)
    slam = driving and IfCondition(LaunchConfiguration('slam')).evaluate(context)
    controller = LaunchConfiguration('controller').perform(context)
    velocity_topic = LaunchConfiguration('cmd_vel_topic')
    calibration = None
    if driving:
        bringup = Path(get_package_share_directory('go2_fastlio2_bringup'))
        calibration = yaml.safe_load((bringup / 'params' / 'sensors.yaml').read_text())
    description = make_robot_description(context, package_share, camera, calibration)
    robot_description = ParameterValue(description, value_type=str)
    x, y, z, yaw = [LaunchConfiguration(argument) for argument in SPAWN_ARGS]
    nodes = [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': True,
                'publish_frequency': 60.0,
            }],
            remappings=[('joint_states', '/sim/joint_states')] if driving else [],
            output='screen',
        ),
        Node(
            package='gazebo_ros', executable='spawn_entity.py',
            arguments=['-entity', 'go2', '-topic', 'robot_description',
                       '-x', x, '-y', y, '-z', z, '-Y', yaw],
            output='screen',
        ),
    ]
    if driving and controller == 'guide':
        nodes += launch_guide(velocity_topic)
    elif driving and controller == 'champ':
        nodes.append(Node(
            package='champ_base', executable='quadruped_controller_node',
            name='quadruped_controller', output='screen',
            parameters=[str(package_share / 'config' / 'champ_go2.yaml'),
                        {'urdf': robot_description, 'use_sim_time': True}],
            remappings=[('cmd_vel/smooth', velocity_topic)],
        ))
    if slam:
        nodes += launch_slam(bringup, calibration, robot_description)[:1]
    elif not driving:
        nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--x', x, '--y', y, '--z', z, '--yaw', yaw,
                       '--frame-id', 'world', '--child-frame-id', 'base'],
        ))
    if driving and IfCondition(LaunchConfiguration('rviz')).evaluate(context):
        config = package_share / 'rviz' / 'go2_sim.rviz'
        nodes.append(Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', str(config)] + ([] if slam else ['-f', 'base']),
            parameters=[{'use_sim_time': True}],
            output='screen',
        ))
    return nodes


def launch_guide(velocity_topic):
    def spawner(controller):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[controller, '--controller-manager', '/controller_manager'],
                    output='screen')

    def start_after(name, next_node):
        def on_exit(event, _context):
            if event.returncode != 0:
                return [Shutdown(reason=f'Unable to start {name}')]
            return [next_node]
        return on_exit

    pd = spawner('leg_pd_controller')
    guide = spawner('unitree_guide_controller')
    bridge = Node(
        package='go2_gazebo', executable='guide_velocity_bridge',
        parameters=[{'use_sim_time': True}],
        remappings=[('/sim/cmd_vel', velocity_topic)], output='screen')
    return [
        RegisterEventHandler(OnProcessExit(target_action=pd, on_exit=start_after('leg PD', guide))),
        RegisterEventHandler(OnProcessExit(target_action=guide, on_exit=start_after('Unitree Guide', bridge))),
        pd,
    ]


def generate_launch_description():
    package_share = Path(get_package_share_directory('go2_gazebo'))
    gazebo_launch = Path(get_package_share_directory('gazebo_ros')) / 'launch' / 'gazebo.launch.py'
    camera = ET.parse(package_share / 'urdf' / 'd435i.urdf').getroot()
    mount = camera.find("joint[@name='camera_joint']/origin")
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('pause', default_value='false'),
        DeclareLaunchArgument('seed'),
        DeclareLaunchArgument('drive', default_value='false'),
        DeclareLaunchArgument('controller', default_value='onnx', choices=['guide', 'onnx', 'champ']),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/sim/cmd_vel',
                              description='geometry_msgs/Twist input for Go2 locomotion'),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('camera_rate', default_value='30', choices=['15', '30']),
        DeclareLaunchArgument('policy', default_value='', description='Go2 velocity policy ONNX file'),
        DeclareLaunchArgument('policy_config', default_value='', description='Matching deploy.yaml'),
        *[DeclareLaunchArgument(name, default_value=value) for name, value in SPAWN_ARGS.items()],
        DeclareLaunchArgument(
            'world', default_value=str(package_share / 'worlds' / 'camera_demo.world'),
            description='Gazebo world file',
        ),
        DeclareLaunchArgument(
            'camera_xyz', default_value=mount.attrib['xyz'],
            description='Camera depth origin relative to base, in metres',
        ),
        DeclareLaunchArgument(
            'camera_rpy', default_value=mount.attrib['rpy'],
            description='Camera roll, pitch and yaw relative to base, in radians',
        ),
        OpaqueFunction(function=launch_robot, args=[package_share, camera]),
        AppendEnvironmentVariable('GAZEBO_PLUGIN_PATH', str(package_share.parents[1] / 'lib')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_launch)),
            launch_arguments=dict({name: LaunchConfiguration(name) for name in ('gui', 'world', 'pause', 'seed')},lockstep='true').items(),
        ),
    ])
