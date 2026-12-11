# UFACTORY xArm6 simulated in MuJoCo with mujoco_ros2_control and the ohrc_menagerie model
# (ohrc_menagerie/models/ufactory_xarm6, converted from xarm_description).
# The Gazebo Classic version of this launch file is in the git history (before the MuJoCo simulation).
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONTROLLERS = ['joint_state_broadcaster', 'joint_position_controller']
MODEL_DIR = 'ufactory_xarm6'
ROBOT_FILE = 'xarm6.xml'
JOINT_MAP = {f'joint{i}': f'joint{i}' for i in range(1, 7)}
XACRO_MAPPINGS = {'dof': '6', 'robot_type': 'xarm', 'attach_to': 'world'}


def get_sim_robot():
    """Simulation interface used by multi_robot_sim.launch.py.

    Unlike launch_setup below (MuJoCo), this uses Gazebo Sim (gz_ros2_control) so that
    the xArm6 can share a world with the other robots.
    """
    import xacro
    controllers_file = os.path.join(get_package_share_directory('ohrc_hw_config'), 'config', 'xarm6', 'xarm6_controllers.yaml')
    doc = xacro.process_file(
        os.path.join(get_package_share_directory('xarm_description'), 'urdf', 'xarm_device.urdf.xacro'),
        mappings={
            'dof': '6',
            'robot_type': 'xarm',
            'velocity_control': 'true',
            'ros2_control_plugin': 'gz_ros2_control/GazeboSimSystem',
            'ros2_control_params': controllers_file,
            'attach_to': 'world',
        })
    return {
        'backend': 'gz',
        'description': doc.toxml(),
        'controllers': ['joint_state_broadcaster', 'xarm6_vel_controller'],
        'resource_paths': [os.path.dirname(get_package_share_directory('xarm_description'))],
    }


def load_ohrc_mujoco():
    path = os.path.join(get_package_share_directory('ohrc_hw_config'), 'config', 'ohrc_mujoco.py')
    spec = importlib.util.spec_from_file_location('ohrc_mujoco', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def launch_setup(context: LaunchContext):
    ohrc_mujoco = load_ohrc_mujoco()
    xarm_description = get_package_share_directory('xarm_description')
    robot_description = ohrc_mujoco.get_robot_description(
        os.path.join(xarm_description, 'urdf', 'xarm_device.urdf.xacro'), XACRO_MAPPINGS,
        MODEL_DIR, ROBOT_FILE, JOINT_MAP,
        headless=LaunchConfiguration('headless').perform(context) == 'true')
    controllers_file = os.path.join(
        get_package_share_directory('ohrc_hw_config'), 'config', 'xarm6', 'sim', 'xarm6_sim_controllers.yaml')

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
        arguments=['--display-config', os.path.join(xarm_description, 'rviz', 'display.rviz'), '-f', 'world'],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    return [robot_state_publisher, rviz] + ohrc_mujoco.get_control_nodes(controllers_file, CONTROLLERS)


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('rviz', default_value='false',
                              description='true/false for visualizing the robot in rviz'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true/false for running MuJoCo without its window'),
    ]
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
