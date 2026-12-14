"""Helpers to simulate OpenHRC robots in MuJoCo with mujoco_ros2_control.

The robot model is taken from ohrc_menagerie (robots not in MuJoCo Menagerie) or from MuJoCo Menagerie
(fetched by `setup.sh mujoco`), with its actuators unchanged,
so the robot is controlled through the position command interface of its Menagerie position actuators.
At launch time, its joints are renamed to the URDF joint names and an initial keyframe is added. The URDF
stays the kinematic model for OpenHRC and RViz; only its ros2_control block is replaced by one using the
MuJoCo hardware interface.
"""
import os
import tempfile
import xml.dom.minidom
import xml.etree.ElementTree as ET

import numpy as np

import xacro
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.actions import Shutdown
from launch_ros.actions import Node

MENAGERIE_ENV = 'MUJOCO_MENAGERIE_PATH'
KEYFRAME = 'ohrc_initial'


def find_menagerie_dir(menagerie_dir=''):
    """
    Return the MuJoCo Menagerie directory.

    Search order: the given directory, $MUJOCO_MENAGERIE_PATH, and <workspace>/src/mujoco_menagerie
    (where setup.sh clones it) for every parent directory of the ohrc_hw_config install.

    If not found, raise a RuntimeError and instructs the user to run setup.sh mujoco to install it.
    """
    if menagerie_dir:
        if not os.path.isdir(menagerie_dir):
            raise RuntimeError(f'MuJoCo Menagerie directory {menagerie_dir} does not exist.')
        return menagerie_dir
    candidates = [os.environ.get(MENAGERIE_ENV, '')]
    path = get_package_share_directory('ohrc_hw_config')
    while os.path.dirname(path) != path:
        path = os.path.dirname(path)
        candidates.append(os.path.join(path, 'src', 'mujoco_menagerie'))
    for candidate in candidates:
        if candidate and os.path.isdir(candidate):
            return candidate
    raise RuntimeError('MuJoCo Menagerie not found. Run "OpenHRC/setup.sh mujoco", '
                       f'or set {MENAGERIE_ENV} or the menagerie_dir launch argument.')


def find_model_dir(model_dir, menagerie_dir=''):
    """
    Return the directory of the MuJoCo model <model_dir>.

    Models of ohrc_menagerie (robots that are not in MuJoCo Menagerie, see its README) are used first; the
    others are taken from MuJoCo Menagerie (see find_menagerie_dir), which is then only needed for them.
    """
    if not menagerie_dir:
        try:
            ohrc_model_dir = os.path.join(get_package_share_directory('ohrc_menagerie'), 'models', model_dir)
            if os.path.isdir(ohrc_model_dir):
                return ohrc_model_dir
        except PackageNotFoundError:
            pass
    return os.path.join(find_menagerie_dir(menagerie_dir), model_dir)


def get_initial_positions(doc, joints):
    """
    Cross reference joints with the URDF ros2_control block to extract their initial positions.
    """
    positions = {name: 0.0 for name in joints}
    for ros2_control in doc.getElementsByTagName('ros2_control'):
        for joint in ros2_control.getElementsByTagName('joint'):
            if joint.getAttribute('name') not in positions:
                continue
            for state in joint.getElementsByTagName('state_interface'):
                if state.getAttribute('name') != 'position':
                    continue
                for param in state.getElementsByTagName('param'):
                    if param.getAttribute('name') == 'initial_value':
                        positions[joint.getAttribute('name')] = float(param.firstChild.data)
    return [positions[name] for name in joints]


def make_scene(model_dir, robot_file, joint_map, initial_positions, timestep=0.001):
    """
    Write a MuJoCo scene for the Menagerie robot <model_dir>/<robot_file> and return its path.

    joint_map maps the Menagerie joint names to the URDF joint names. Every joint of the model must be in
    joint_map. initial_positions are the initial joint positions in the order of
    joint_map. The scene of the Menagerie model (scene.xml) is used with the robot replaced by the modified one.
    """
    model_dir = os.path.abspath(model_dir) # Get the absolute path of the MJCF model.
    robot = ET.parse(os.path.join(model_dir, robot_file)).getroot() # Load the MJCF robot model.

    compiler = robot.find('compiler')
    if compiler is not None:
        for attr in ('assetdir', 'meshdir', 'texturedir'):
            if compiler.get(attr) is not None:
                compiler.set(attr, os.path.join(model_dir, compiler.get(attr))) # Insert the absolute path of the asset directories.
    option = robot.find('option')
    if option is None:
        option = ET.SubElement(robot, 'option')
    option.set('timestep', str(timestep)) # Match the simulation timestep with the controller update_rate. 

    model_joints = [el.get('name') for el in robot.iter('joint') if el.get('name')] # Parse all joint names from the robot model.
    if sorted(model_joints) != sorted(joint_map):
        raise RuntimeError(f'Joints of {robot_file} {model_joints} do not match the joint map {list(joint_map)}.')
    # <joint> is also the tag of joint references in <equality> and <tendon> (joint, joint1, joint2 attributes).
    for el in robot.iter():
        for attr in ('name', 'joint', 'joint1', 'joint2') if el.tag == 'joint' else ('joint', 'joint1', 'joint2'):
            if el.get(attr) in joint_map:
                el.set(attr, joint_map[el.get(attr)]) # Replace the joint name with the corresponding name from the joint map.

    actuators = robot.find('actuator')
    # Menagerie models have one actuator per joint. Uncomment when using robots not maintained in the Menagerie.
    # (mujoco_ros2_control only warns and leaves such a joint passive).
    # actuated = [] if actuators is None else [actuator.get('joint') for actuator in actuators]
    # for joint in joint_map.values():
    #     if joint not in actuated:
    #         raise RuntimeError(f'No actuator for joint {joint} in {robot_file}.')

    # The Menagerie keyframes are replaced by one at the initial pose of the URDF. 
    for keyframe in robot.findall('keyframe'):
        robot.remove(keyframe)
    initial = dict(zip(joint_map.values(), initial_positions)) # Build a dictionary mapping joint names to their initial positions.
    qpos = ' '.join(f'{initial[joint_map[name]]:g}' for name in model_joints) # Extreact the initial positions for all joints in the model.
    ctrl = ' '.join(f'{initial.get(actuator.get("joint"), 0.0):g}' for actuator in actuators) # Extract the initial control values for all actuators.
    ET.SubElement(ET.SubElement(robot, 'keyframe'), 'key', name=KEYFRAME, qpos=qpos, ctrl=ctrl)

    scene = ET.parse(os.path.join(model_dir, 'scene.xml')).getroot()
    scene.find('include').set('file', robot_file)

    out_dir = tempfile.mkdtemp(prefix='ohrc_mujoco_') 
    ET.ElementTree(robot).write(os.path.join(out_dir, robot_file))
    scene_file = os.path.join(out_dir, 'scene.xml')
    ET.ElementTree(scene).write(scene_file)
    return scene_file


def set_ros2_control(doc, joints, scene_file, headless=False):
    """Replace the ros2_control block and Gazebo tags of a URDF (minidom document) with the MuJoCo interface."""
    root = doc.documentElement
    for el in list(root.childNodes):
        if el.nodeType == el.ELEMENT_NODE and el.tagName in ('ros2_control', 'gazebo'):
            root.removeChild(el)

    def element(parent, tag, text=None, **attrs):
        el = doc.createElement(tag)
        for k, v in attrs.items():
            el.setAttribute(k, v)
        if text is not None:
            el.appendChild(doc.createTextNode(text))
        parent.appendChild(el)
        return el

    ros2_control = element(root, 'ros2_control', name='MujocoSystem', type='system')
    hardware = element(ros2_control, 'hardware')  
    element(hardware, 'plugin', 'mujoco_ros2_control/MujocoSystemInterface')
    element(hardware, 'param', scene_file, name='mujoco_model')
    element(hardware, 'param', KEYFRAME, name='initial_keyframe')
    element(hardware, 'param', str(headless).lower(), name='headless')
    for name in joints:
        joint = element(ros2_control, 'joint', name=name)
        element(joint, 'command_interface', name='position')
        for state in ('position', 'velocity', 'effort'):
            element(joint, 'state_interface', name=state)


def _rpy_to_matrix(rpy):
    r, p, y = rpy
    rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def _fixed_origin(xyz, rpy, joint_type, axis, position):
    """Origin (xyz, rpy) of a joint fixed at position: its motion is folded into the origin
    (same as fixed_origin in ohrc_menagerie/tools/urdf_to_mjcf.py)."""
    xyz, rpy, axis = np.array(xyz, float), np.array(rpy, float), np.array(axis, float) / np.linalg.norm(axis)
    rot = _rpy_to_matrix(rpy)
    if joint_type == 'prismatic':
        return xyz + rot @ axis * position, rpy
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    m = rot @ (np.eye(3) + np.sin(position) * k + (1 - np.cos(position)) * k @ k)
    return xyz, np.array([np.arctan2(m[2, 1], m[2, 2]), np.arcsin(np.clip(-m[2, 0], -1, 1)), np.arctan2(m[1, 0], m[0, 0])])


def fix_joints(doc, joints):
    """
    Make URDF joints fixed, matching joints fixed in the MuJoCo model (e.g. a carried gripper).

    joints: {joint name: position} (or a list of names, fixed at 0), with the positions used for the model.
    """
    joints = joints if isinstance(joints, dict) else {name: 0.0 for name in joints}
    found = set()
    for joint in doc.documentElement.getElementsByTagName('joint'):
        name = joint.getAttribute('name')
        if joint.parentNode is not doc.documentElement or name not in joints:
            continue
        if joints[name]:
            origins = joint.getElementsByTagName('origin')
            origin = origins[0] if origins else joint.appendChild(doc.createElement('origin'))
            axes = joint.getElementsByTagName('axis')
            axis = axes[0].getAttribute('xyz') if axes else '1 0 0'
            xyz, rpy = _fixed_origin((origin.getAttribute('xyz') or '0 0 0').split(),
                                     (origin.getAttribute('rpy') or '0 0 0').split(),
                                     joint.getAttribute('type'), axis.split(), joints[name])
            origin.setAttribute('xyz', ' '.join(f'{v:.9g}' for v in xyz))
            origin.setAttribute('rpy', ' '.join(f'{v:.9g}' for v in rpy))
        joint.setAttribute('type', 'fixed')
        for tag in ('limit', 'mimic', 'axis', 'dynamics', 'safety_controller'):
            for el in list(joint.getElementsByTagName(tag)):
                joint.removeChild(el)
        found.add(name)
    if set(joints) - found:
        raise RuntimeError(f'Joints to fix not found in the URDF: {sorted(set(joints) - found)}')


def get_robot_description(xacro_file, mappings, model_dir, robot_file, joint_map, menagerie_dir='',
                          headless=False, fixed_joints=()):
    """
    URDF (string) for mujoco_ros2_control from xacro_file, with the scene built from the robot
    <model_dir>/<robot_file> of ohrc_menagerie or MuJoCo Menagerie (see find_model_dir).
    joint_map maps the model joint names to the URDF joint names. fixed_joints ({name: position} or a list
    of names fixed at 0) are URDF joints that are fixed in the model; they are made fixed at the same position in the
    URDF too, so that their links still get a transform and match the model.
    """
    doc = xacro.process_file(xacro_file, mappings=mappings)
    if not isinstance(doc, xml.dom.minidom.Document):
        raise RuntimeError(f'The given xacro file {xacro_file} is not a valid xml format.')
    fix_joints(doc, fixed_joints)
    joints = list(joint_map.values())
    scene_file = make_scene(find_model_dir(model_dir, menagerie_dir), robot_file,
                            joint_map, get_initial_positions(doc, joints))
    set_ros2_control(doc, joints, scene_file, headless)
    return doc.toxml()


def get_control_nodes(controllers_file, controllers):
    """ros2_control node of mujoco_ros2_control (which runs the simulation) and the controller spawner."""
    control_node = Node(
        package='mujoco_ros2_control',
        executable='ros2_control_node',
        output='both',
        emulate_tty=True,
        parameters=[{'use_sim_time': True}, controllers_file],
        # On Humble, the controller manager reads the URDF from ~/robot_description.
        remappings=[('~/robot_description', '/robot_description')] if os.environ.get('ROS_DISTRO') == 'humble' else [],
        on_exit=Shutdown(),
    )
    spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=controllers + ['--controller-manager-timeout', '30'],
        output='screen',
    )
    return [control_node, spawner]
