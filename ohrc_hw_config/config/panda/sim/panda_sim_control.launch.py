# Panda (Franka Emika Robot) simulated in MuJoCo with mujoco_ros2_control and the MuJoCo Menagerie model.
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROBOT_TYPE = 'fer'
CONTROLLERS = ['joint_state_broadcaster', 'joint_position_controller']
MENAGERIE_MODEL_DIR = 'franka_emika_panda'
MENAGERIE_ROBOT_FILE = 'panda_nohand.xml'
JOINT_MAP = {f'joint{i}': f'{ROBOT_TYPE}_joint{i}' for i in range(1, 8)}


def load_ohrc_mujoco():
    path = os.path.join(get_package_share_directory('ohrc_hw_config'), 'config', 'ohrc_mujoco.py')
    spec = importlib.util.spec_from_file_location('ohrc_mujoco', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def launch_setup(context: LaunchContext):
    ohrc_mujoco = load_ohrc_mujoco()
    franka_description = get_package_share_directory('franka_description')
    robot_description = ohrc_mujoco.get_robot_description(
        os.path.join(franka_description, 'robots', ROBOT_TYPE, f'{ROBOT_TYPE}.urdf.xacro'),
        {'robot_type': ROBOT_TYPE, 'hand': 'false', 'ros2_control': 'true', 'use_fake_hardware': 'true',
         'connected_to': 'world'},
        MENAGERIE_MODEL_DIR, MENAGERIE_ROBOT_FILE, JOINT_MAP,
        LaunchConfiguration('menagerie_dir').perform(context),
        LaunchConfiguration('headless').perform(context) == 'true')
    controllers_file = os.path.join(
        get_package_share_directory('ohrc_hw_config'), 'config', 'panda', 'sim', 'panda_sim_controllers.yaml')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[{'robot_description': robot_description}],
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['--display-config', os.path.join(franka_description, 'rviz', 'visualize_franka.rviz'),
                   '-f', 'world'],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    return [robot_state_publisher, rviz] + ohrc_mujoco.get_control_nodes(controllers_file, CONTROLLERS)


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('rviz', default_value='false',
                              description='true/false for visualizing the robot in rviz'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true/false for running MuJoCo without its window'),
        DeclareLaunchArgument('menagerie_dir', default_value='',
                              description='MuJoCo Menagerie directory (default: found automatically, see sim.md)'),
    ]
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
