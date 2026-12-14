# Kinova Gen3 Lite simulated in MuJoCo with mujoco_ros2_control and the ohrc_menagerie model
# (ohrc_menagerie/models/kinova_gen3_lite, converted from kortex_description). The gripper is carried but not
# actuated: its joints are fixed, closed, in the model and in the URDF.
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONTROLLERS = ['joint_state_broadcaster', 'joint_position_controller']
MODEL_DIR = 'kinova_gen3_lite'
ROBOT_FILE = 'gen3_lite.xml'
JOINT_MAP = {f'joint_{i}': f'joint_{i}' for i in range(1, 7)}
# Closed gripper, as fixed in the model (see the comment at the top of ohrc_menagerie gen3_lite.xml).
GRIPPER_JOINTS = {'right_finger_bottom_joint': 0.8, 'right_finger_tip_joint': -0.321,
                  'left_finger_bottom_joint': 0.8, 'left_finger_tip_joint': -0.321}
# The URDF of kortex_bringup gen3_lite.launch.py for the real robot (its ros2_control block is replaced). Keep
# use_fake_hardware false: the fake hardware variant defines the finger frames differently from the model.
XACRO_FILE = os.path.join('robots', 'gen3_lite_gen3_lite_2f.xacro')
XACRO_MAPPINGS = {}


def load_ohrc_mujoco():
    path = os.path.join(get_package_share_directory('ohrc_hw_config'), 'config', 'ohrc_mujoco.py')
    spec = importlib.util.spec_from_file_location('ohrc_mujoco', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def launch_setup(context: LaunchContext):
    ohrc_mujoco = load_ohrc_mujoco()
    kortex_description = get_package_share_directory('kortex_description')
    robot_description = ohrc_mujoco.get_robot_description(
        os.path.join(kortex_description, XACRO_FILE), XACRO_MAPPINGS,
        MODEL_DIR, ROBOT_FILE, JOINT_MAP,
        headless=LaunchConfiguration('headless').perform(context) == 'true',
        fixed_joints=GRIPPER_JOINTS)
    controllers_file = os.path.join(
        get_package_share_directory('ohrc_hw_config'), 'config', 'gen3_lite', 'sim', 'gen3_lite_sim_controllers.yaml')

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
        arguments=['--display-config', os.path.join(kortex_description, 'rviz', 'view_robot.rviz'), '-f', 'world'],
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
