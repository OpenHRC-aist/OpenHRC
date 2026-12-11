#!/usr/bin/env python3
# Real-robot bringup of the UFACTORY xArm6 for OpenHRC (joint velocity control).
#
# Starts robot_state_publisher, the xArm ros2_control hardware (uf_robot_hardware/UFRobotSystemHardware)
# in joint velocity mode, and spawns joint_state_broadcaster + xarm6_vel_controller from
# ohrc_hw_config/config/xarm6/xarm6_controllers.yaml.
#
# Usage:
#   ros2 launch ohrc_hw_config xarm6_real_control.launch.py robot_ip:=192.168.1.xxx

import os
from pathlib import Path

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from uf_ros_lib.uf_robot_utils import get_xacro_content, generate_robot_api_params, generate_ros2_control_params_temp_file


def launch_setup(context, *args, **kwargs):
    robot_ip = LaunchConfiguration('robot_ip')
    report_type = LaunchConfiguration('report_type')
    limited = LaunchConfiguration('limited')
    update_rate = LaunchConfiguration('update_rate').perform(context)

    if not robot_ip.perform(context):
        raise RuntimeError('robot_ip is required, e.g. robot_ip:=192.168.1.xxx')

    ros2_control_params = generate_ros2_control_params_temp_file(
        os.path.join(get_package_share_directory('ohrc_hw_config'), 'config', 'xarm6', 'xarm6_controllers.yaml'),
        update_rate=int(update_rate) if update_rate else None,
        robot_type='xarm',
    )

    robot_description = {
        'robot_description': get_xacro_content(
            context,
            xacro_file=Path(get_package_share_directory('xarm_description')) / 'urdf' / 'xarm_device.urdf.xacro',
            robot_ip=robot_ip,
            report_type=report_type,
            dof='6',
            robot_type='xarm',
            prefix='',
            hw_ns='xarm',
            limited=limited,
            velocity_control='true',
            ros2_control_plugin='uf_robot_hardware/UFRobotSystemHardware',
            attach_to='world',
        )
    }

    robot_params = generate_robot_api_params(
        os.path.join(get_package_share_directory('xarm_api'), 'config', 'xarm_params.yaml'),
        os.path.join(get_package_share_directory('xarm_api'), 'config', 'xarm_user_params.yaml'),
        '', node_name='ufactory_driver',
    )

    # OpenHRC fetches the URDF from the node named "robot_state_publisher".
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[robot_description, ros2_control_params, robot_params],
    )

    # joint_state_broadcaster publishes /joint_states (position + velocity) at the controller_manager rate.
    spawner_nodes = [
        Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=[controller, '--controller-manager', '/controller_manager'],
        )
        for controller in ('joint_state_broadcaster', 'xarm6_vel_controller')
    ]

    return [robot_state_publisher_node, ros2_control_node, *spawner_nodes]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='', description='IP address of the xArm control box'),
        DeclareLaunchArgument('report_type', default_value='normal', description='xArm report type: normal, rich or dev'),
        DeclareLaunchArgument('limited', default_value='false', description='Use the reduced joint limits of the URDF'),
        DeclareLaunchArgument('update_rate', default_value='',
                              description='controller_manager rate [Hz]; empty keeps the value of xarm6_controllers.yaml (250)'),
        OpaqueFunction(function=launch_setup),
    ])
