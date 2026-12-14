# Universal Robots UR3 simulated in MuJoCo with mujoco_ros2_control and the ohrc_menagerie model
# (ohrc_menagerie/models/universal_robots_ur3, converted from ur_description).
# The Gazebo simulation of ur_simulation_gz (see sim.md) is an alternative.
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONTROLLERS = ['joint_state_broadcaster', 'joint_position_controller']
MODEL_DIR = 'universal_robots_ur3'
ROBOT_FILE = 'ur3.xml'
JOINT_MAP = {name: name for name in ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                                     'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']}
# The URDF of ur_robot_driver for the real robot (its ros2_control block is replaced), with the xacro arguments
# the model was converted with. It starts at the initial positions of ur_description (arm pointing up).
XACRO_FILE = os.path.join('urdf', 'ur.urdf.xacro')
XACRO_MAPPINGS = {'ur_type': 'ur3', 'name': 'ur3'}


def load_ohrc_mujoco():
    path = os.path.join(get_package_share_directory('ohrc_hw_config'), 'config', 'ohrc_mujoco.py')
    spec = importlib.util.spec_from_file_location('ohrc_mujoco', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def launch_setup(context: LaunchContext):
    ohrc_mujoco = load_ohrc_mujoco()
    ur_description = get_package_share_directory('ur_description')
    robot_description = ohrc_mujoco.get_robot_description(
        os.path.join(ur_description, XACRO_FILE), XACRO_MAPPINGS,
        MODEL_DIR, ROBOT_FILE, JOINT_MAP,
        headless=LaunchConfiguration('headless').perform(context) == 'true')
    controllers_file = os.path.join(
        get_package_share_directory('ohrc_hw_config'), 'config', 'ur3', 'sim', 'ur3_sim_controllers.yaml')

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
        arguments=['--display-config', os.path.join(ur_description, 'rviz', 'view_robot.rviz'), '-f', 'world'],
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
