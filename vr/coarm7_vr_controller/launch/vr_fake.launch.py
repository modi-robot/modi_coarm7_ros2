"""CoArm7 VR entry point using only the uncommissioned Fake Hardware configuration."""
import os
from pathlib import Path
import runpy
import tempfile
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import ExecutableInPackage


PACKAGE = 'coarm7_vr_controller'
HARDWARE = 'CoArm7HardwareOffline'
AXES = tuple(f'{side}_joint{joint}' for side in 'LR' for joint in range(1, 8))
OS_ACCELERATION = 51.8362787842


def plugin_env(package, library):
    # Keep affected MoveIt 2.5.10 plugin callbacks mapped through shutdown.
    lib = Path(get_package_prefix(package)) / 'lib' / library
    if not lib.is_file() or lib.resolve().name != lib.name + '.2.5.10':
        return {}
    return {'LD_PRELOAD': ':'.join(filter(None, (str(lib), os.environ.get('LD_PRELOAD'))))}


def live_rviz_config(bringup, directory):
    """Use TF for the live robot while retaining the MoveIt planning display."""
    data = yaml.safe_load((bringup / 'rviz/coarm7.rviz').read_text())
    manager = data['Visualization Manager']
    manager['Global Options']['Frame Rate'] = 60
    displays = manager['Displays']
    planning = next(d for d in displays if d['Class'] == 'moveit_rviz_plugin/MotionPlanning')
    planning['Scene Robot'].update({'Show Robot Visual': False, 'Show Robot Collision': False})
    planning['Planning Request']['Goal State Alpha'] = 0.25
    displays.insert(displays.index(planning), {
        'Class': 'rviz_default_plugins/RobotModel', 'Name': 'CoArm7 live (TF)',
        'Enabled': True, 'Value': True, 'Visual Enabled': True, 'Collision Enabled': False,
        'Alpha': 1.0, 'Update Interval': 0.0, 'TF Prefix': '',
        'Description Source': 'Topic',
        'Description Topic': {
            'Value': '/robot_description', 'History Policy': 'Keep Last', 'Depth': 1,
            'Reliability Policy': 'Reliable', 'Durability Policy': 'Transient Local',
        },
    })
    path = directory / 'vr_fake.rviz'
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    return path


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def enabled(name):
        return IfCondition(LaunchConfiguration(name)).evaluate(context)

    if any(key in os.environ for key in (
        'VR_TELEOP_REAL', 'VR_TELEOP_ARM', 'VR_TELEOP_GRIPPERS', 'VR_TELEOP_LOCAL',
        'VR_TELEOP_SESSION_SOCKET',
    )):
        raise RuntimeError('Start VR Fake Hardware outside a real teleoperation session')

    bringup = Path(share('coarm7_bringup'))
    stack = runpy.run_path(str(bringup / 'launch/stack.py'))
    offline_path = Path(share('coarm7_hardware')) / 'config/offline.yaml'
    offline = yaml.safe_load(offline_path.read_text())
    if offline.get('transport') != 'fake' or offline.get('commissioning_confirmed') is not False:
        raise RuntimeError('VR requires an uncommissioned Fake Hardware configuration')

    controllers = yaml.safe_load((bringup / 'config/controllers_driver.yaml').read_text())
    manager = controllers['controller_manager']['ros__parameters']
    if manager['update_rate'] != 200 or offline['timing']['period_us'] != 5000:
        raise RuntimeError('VR requires 200 Hz control and 5000 us Fake Hardware')

    robot = stack['description'](offline_path, transport='fake')
    xml = ET.fromstring(robot['robot_description'])
    control = xml.find(f"ros2_control[@name='{HARDWARE}']")
    if control is None or control.findtext('hardware/plugin') != 'coarm7_hardware/CoArm7System':
        raise RuntimeError(f'VR requires {HARDWARE}')
    # The VR controller claims the marker together with all 14 arm axes.
    # The ordinary MoveIt controllers retain the original Fake limits.
    gpio = ET.SubElement(control, 'gpio', name='coarm7_vr')
    ET.SubElement(gpio, 'command_interface', name='os_limits')
    robot['robot_description'] = ET.tostring(xml, encoding='unicode')

    joint_limits = [xml.find(f"joint[@name='{joint}']/limit") for joint in AXES]
    controller = {
        'lower': [float(limit.get('lower')) for limit in joint_limits],
        'upper': [float(limit.get('upper')) for limit in joint_limits],
        'speed': [float(limit.get('velocity')) for limit in joint_limits],
        'accel': [OS_ACCELERATION] * len(AXES),
        'brake_accel': [OS_ACCELERATION] * len(AXES),
        'model_xml': robot['robot_description'],
        'update_rate': manager['update_rate'],
        'os_profile': True,
        'tracking_mode': value('tracking_mode'),
        'pose_format': 81,
        'wrist_control': enabled('wrist_control'),
    }
    manager[PACKAGE] = {'type': f'{PACKAGE}/Controller'}
    controllers[PACKAGE] = {'ros__parameters': controller}
    controllers['joint_state_broadcaster']['ros__parameters']['update_rate'] = 100

    config_dir = Path(share(PACKAGE)) / 'config'
    profile = yaml.safe_load((config_dir / 'teleop.yaml').read_text())
    home = yaml.safe_load((config_dir / 'coarm7_fake_home.yaml').read_text())
    for arm in profile['arms']:
        arm['home_deg'] = home[arm['hand']]
    session = tempfile.TemporaryDirectory(prefix='coarm7-vr-fake-')
    directory = Path(session.name)
    profile_path = directory / 'teleop.yaml'
    profile_path.write_text(yaml.safe_dump(profile, sort_keys=False))
    config_path = directory / 'controllers.yaml'
    config_path.write_text(yaml.safe_dump(controllers, sort_keys=False))
    shutdown = RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: session.cleanup()))

    active = ('joint_state_broadcaster', 'left_gripper_controller', 'right_gripper_controller', PACKAGE)
    state_publisher, static_tf, *control_nodes = stack['control_nodes'](
        robot, config_path, hardware_component=HARDWARE, controllers=active)
    control_nodes.extend(Node(
        package='controller_manager', executable='spawner',
        arguments=[arm, '--inactive', '--controller-manager-timeout', '60'],
    ) for arm in ('left_arm_controller', 'right_arm_controller'))
    nodes = [shutdown, GroupAction(actions=[
        SetParameter(name='publish_frequency', value=200.0), state_publisher,
    ]), static_tf, *control_nodes]

    extra = {'move_group': plugin_env('moveit_simple_controller_manager',
                                      'libmoveit_simple_controller_manager.so')}
    move_group, _ = stack['moveit_nodes'](robot, remote_env=extra)
    nodes.append(move_group)
    if enabled('rviz'):
        display = live_rviz_config(bringup, directory)
        nodes.append(Node(package='rviz2', executable='rviz2', arguments=['-d', str(display)],
                          parameters=stack['moveit_parameters'](robot),
                          additional_env=plugin_env('moveit_ros_visualization',
                                                    'libmoveit_motion_planning_rviz_plugin_core.so')))
    nodes.append(Node(package=PACKAGE, executable='scene_guard', output='screen',
                      parameters=[{'base_frame': profile['frame']}]))
    if enabled('server'):
        port = int(value('port'))
        if not 1 <= port <= 65535:
            raise ValueError('Invalid WebXR port')
        grippers = enabled('grippers')
        vr_env = {
            'VR_TELEOP_POSE': '1',
            'VR_TELEOP_AGILE_FILTER': '1' if value('hand_filter') == 'agile' else '0',
            'VR_TELEOP_PROFILE': str(profile_path),
        }
        if enabled('lan'):
            launcher = ExecutableInPackage(package='modi_vr_teleop', executable='run_modi_vr_teleop.sh')
            driver = '--ros2-grippers' if grippers else '--ros2-control'
            nodes.append(ExecuteProcess(cmd=[launcher, driver, '--lan'], output='screen',
                                        additional_env={**vr_env, 'TELEOP_PORT': str(port)}))
        else:
            nodes.append(Node(package='modi_vr_teleop', executable='modi_vr_teleop_node',
                              arguments=['--ros-args', '-p', 'robot.driver:=ros2_control_interface',
                                         '-p', f'robot.ros2.profile:={profile_path}',
                                         '-p', 'communication.host:=127.0.0.1',
                                         '-p', f'communication.port:={port}',
                                         '-p', f'robot.ros2.enable_gripper:={str(grippers).lower()}'],
                              additional_env=vr_env, output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='coarm7', choices=['coarm7']),
        DeclareLaunchArgument('fake_profile', default_value='os', choices=['os']),
        DeclareLaunchArgument('tracking_mode', default_value='relative_pose', choices=['relative_pose']),
        DeclareLaunchArgument('wrist_control', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('hand_filter', default_value='agile', choices=['agile', 'original']),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('server', default_value='true', description='Start the WebXR front end'),
        DeclareLaunchArgument('lan', default_value='false', description='Use HTTPS and headset pairing'),
        DeclareLaunchArgument('grippers', default_value='false', description='Enable fake EG2 actions from VR'),
        DeclareLaunchArgument('port', default_value='8443'),
        OpaqueFunction(function=setup),
    ])
