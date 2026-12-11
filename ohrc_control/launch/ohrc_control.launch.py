import copy
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

import datetime


def get_parameters(config_file):
    with open(config_file) as f:
        config = yaml.safe_load(f) or {}
    params = {}
    for node_config in config.values():
        params.update((node_config or {}).get('ros__parameters', {}))
    return params


def get_follower_hw(control_config):
    return get_parameters(control_config).get('follower', {}).get('hw', [])


def default_namespaces(robots):
    """Same rule as ohrc_hw_config/config/multi_robot_sim.launch.py: robot name, numbered if repeated."""
    count = {}
    namespaces = []
    for robot in robots:
        if robots.count(robot) == 1:
            namespaces.append(robot)
        else:
            namespaces.append(f'{robot}_{count.get(robot, 0)}')
            count[robot] = count.get(robot, 0) + 1
    return namespaces


def find_robot_configs(robot, controller):
    """(hw_config, control_config) of a robot config name, following the layout of ohrc_hw_config/config:

        <base>/<base>_control_config_<controller>.yaml   shared by the real robot and its simulation
        <base>/real/<base>_hw_config.yaml                 real robot:  robot:=<base>
        <base>/sim/<base>_sim_hw_config.yaml              simulation:  robot:=<base>_sim

    The simulation may override the shared control config with <base>/sim/<base>_sim_control_config_<controller>.yaml.
    """
    config_dir = os.path.join(get_package_share_directory('ohrc_hw_config'), 'config')
    base, variant = (robot[:-len('_sim')], 'sim') if robot.endswith('_sim') else (robot, 'real')

    hw_config = os.path.join(config_dir, base, variant, f'{robot}_hw_config.yaml')
    if not os.path.isfile(hw_config):
        raise RuntimeError(f'Hardware config of robot "{robot}" not found: {hw_config}')
    control_configs = [os.path.join(config_dir, base, variant, f'{robot}_control_config_{controller}.yaml'),
                       os.path.join(config_dir, base, f'{base}_control_config_{controller}.yaml')]
    control_config = next((c for c in control_configs if os.path.isfile(c)), control_configs[-1])
    return hw_config, control_config


def get_multi_robot_configs(robots, hw_config, control_config, controller):
    """Configs for robot:="[a, b]": every robot's hw_config and the first robot's control_config.

    hw_config/control_config are used if given (non-empty); otherwise each robot's configs are found from its
    name (see find_robot_configs). The shared control_freq is the slowest of the robots' control configs.
    """
    unique_robots = list(dict.fromkeys(robots))
    robot_configs = [find_robot_configs(r, controller) for r in unique_robots] if not (hw_config and control_config) else []

    hw_configs = [hw_config] if hw_config else [hw for hw, _ in robot_configs]

    overrides = {}
    if not control_config:
        control_configs = [control for _, control in robot_configs]
        params = [get_parameters(c) for c in control_configs]
        control_config = control_configs[0]
        overrides['control_freq'] = min(float(p['control_freq']) for p in params)
        overrides['self_collision_avoidance'] = all(p.get('self_collision_avoidance', False) for p in params)

    for config in hw_configs + [control_config]:
        if not os.path.isfile(config):
            raise RuntimeError(f'Config file {config} not found.')

    follower_ns = {}
    for robot, ns in zip(robots, default_namespaces(robots)):
        follower_ns.setdefault(robot, []).append(ns)
    return hw_configs, control_config, overrides, follower_ns


def get_follower_overrides(follower_ns, control_config):
    """Build parameters overriding follower.hw/follower.ns of the controller config.

    follower_ns is either a list of namespaces for the single hardware config of control_config
    (e.g. "[fr3_left, fr3_right]") or a mapping from hardware configs to namespaces
    (e.g. "{torobo2_left: [torobo2_left]}").
    """
    if isinstance(follower_ns, str):
        follower_ns = yaml.safe_load(follower_ns) if follower_ns else None
    if follower_ns is None:
        return {}, []

    if isinstance(follower_ns, str):
        follower_ns = [follower_ns]
    if isinstance(follower_ns, list):
        hw = get_follower_hw(control_config)
        if len(hw) != 1:
            raise RuntimeError(
                f'follower_ns as a list requires exactly one follower.hw in {control_config} (found {hw}). '
                'Use a mapping instead, e.g. follower_ns:="{hw_a: [ns_a], hw_b: [ns_b]}"')
        follower_ns = {hw[0]: follower_ns}
    if not isinstance(follower_ns, dict) or not follower_ns:
        raise RuntimeError(f'Invalid follower_ns: {follower_ns}')

    overrides = {'follower.hw': [str(hw) for hw in follower_ns.keys()]}
    namespaces = []
    for hw, ns in follower_ns.items():
        ns = [ns] if isinstance(ns, str) else ns
        if not ns:
            raise RuntimeError(f'No namespace given for {hw} in follower_ns')
        overrides[f'follower.ns.{hw}'] = [str(n) for n in ns]
        namespaces += [str(n) for n in ns]
    return overrides, namespaces


def get_multi_robot_rviz_config(rviz_config, namespaces):
    """Duplicate the robot model and interactive marker displays of rviz_config for each robot namespace."""
    if not any(namespaces):
        return rviz_config

    with open(rviz_config) as f:
        config = yaml.safe_load(f)

    displays = []
    for display in config['Visualization Manager']['Displays']:
        robot_model = display.get('Class', '').endswith('/RobotModel')
        marker = display.get('Class', '').endswith('/InteractiveMarkers')
        if not (robot_model or marker):
            displays.append(display)
            continue

        for ns in namespaces:
            prefix = '/' + ns if ns else ''
            d = copy.deepcopy(display)
            d['Name'] = f"{display['Name']} {ns}".strip()
            if robot_model:
                d['Description Topic']['Value'] = prefix + '/robot_description'
            else:
                d['Interactive Markers Namespace'] = prefix + '/eef_marker'
            displays.append(d)
    config['Visualization Manager']['Displays'] = displays

    with tempfile.NamedTemporaryFile('w', prefix='ohrc_', suffix='.rviz', delete=False) as f:
        yaml.safe_dump(config, f)
        return f.name


def launch_setup(context, *args, **kwargs):
    interface_config = LaunchConfiguration('interface_config').perform(context)
    if interface_config.startswith('[') and interface_config.endswith(']'):
        interface_config = eval(interface_config)

    if not isinstance(interface_config, list):
        interface_config = [interface_config]

    hw_config = [LaunchConfiguration('hw_config').perform(context)]
    control_config = LaunchConfiguration('control_config').perform(context)
    follower_ns = LaunchConfiguration('follower_ns').perform(context)
    multi_robot_overrides = {}

    robots = yaml.safe_load(LaunchConfiguration('robot').perform(context))
    if isinstance(robots, list):
        robots = [str(r) for r in robots]
        hw_config, control_config, multi_robot_overrides, default_follower_ns = get_multi_robot_configs(
            robots, hw_config[0], control_config, LaunchConfiguration('controller').perform(context))
        follower_ns = follower_ns or default_follower_ns
        print(f'[ohrc_control] robots {robots}: hw_config {hw_config}, control_config {control_config}, '
              f'overrides {multi_robot_overrides}')
    else:
        # Configs not given explicitly are found from the robot name (see find_robot_configs).
        if not hw_config[0] or not control_config:
            robot_hw_config, robot_control_config = find_robot_configs(
                str(robots), LaunchConfiguration('controller').perform(context))
            hw_config = hw_config if hw_config[0] else [robot_hw_config]
            control_config = control_config or robot_control_config
        for config in hw_config + [control_config]:
            if not os.path.isfile(config):
                raise RuntimeError(f'Config file {config} not found.')
        print(f'[ohrc_control] robot {robots}: hw_config {hw_config[0]}, control_config {control_config}')

    follower_overrides, namespaces = get_follower_overrides(follower_ns, control_config)
    follower_overrides.update(multi_robot_overrides)
    rviz_config = get_multi_robot_rviz_config(LaunchConfiguration('rviz_config').perform(context), namespaces)

    node_to_start = [
        Node(
            package=[LaunchConfiguration('app_dir')],
            executable=[LaunchConfiguration(
                'interface'), '_', LaunchConfiguration('app')],
            # name=[LaunchConfiguration('interface'), '_', LaunchConfiguration('app')],
            output='screen',
            # prefix=[
            # 'valgrind --leak-check=full --show-leak-kinds=all --track-origins=yes --verbose --log-file=./valgrind_', datetime.datetime.now().isoformat('_', timespec='seconds'), '.log'],
            parameters=hw_config + [
                control_config,
                # {'feedback_mode': LaunchConfiguration('feedback_mode')}
            ]+interface_config+([follower_overrides] if follower_overrides else [])
        ),

        # Uncomment the following lines if you want to include the ft_sensor_filter.launch file
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource([FindPackageShare('ohrc_perception'), '/launch/ft_sensor_filter.launch']),
        #     condition=IfCondition(LaunchConfiguration('use_ft_filter'))
        # ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            arguments=['-d', rviz_config],
            condition=IfCondition(LaunchConfiguration('use_rviz'))
        ),
    ]
    return node_to_start


def generate_launch_description():

    declared_arguments = [
        DeclareLaunchArgument('app', default_value=''),
        DeclareLaunchArgument('robot', default_value='ur5e',
                              description='Robot config name, or a list of them for multiple robots, e.g. "[fr3, panda]" '
                                          '(see ohrc_hw_config/config/multi_robot_sim.launch.py). <robot> is the real '
                                          'robot (config/<robot>/real), <robot>_sim its simulation (config/<robot>/sim)'),
        # vel or vel_trj or vel_pos
        DeclareLaunchArgument('controller', default_value='vel'),
        DeclareLaunchArgument('interface', default_value='marker'),
        # DeclareLaunchArgument(
        #     'feedback_mode', default_value='PositionFeedback'),
        DeclareLaunchArgument('use_ft_filter', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('follower_ns', default_value='',
                              description='Override follower namespaces of control_config, e.g. "[fr3_left, fr3_right]"'),

        DeclareLaunchArgument('app_dir', default_value=[
            'ohrc_', LaunchConfiguration('app')]),
        DeclareLaunchArgument('hw_config', default_value='',
                              description='Hardware config file (default: found from robot, see find_robot_configs)'),


        DeclareLaunchArgument('admittance_config', default_value=[
            FindPackageShare('ohrc_control'), '/config/admittance_config.yaml']),
        DeclareLaunchArgument('control_config', default_value='',
                              description='Control config file (default: found from robot and controller, see find_robot_configs)'),
        DeclareLaunchArgument('interface_config', default_value=[LaunchConfiguration('app_dir'), '/config/', LaunchConfiguration('interface'), '_config.yaml']
                              ),

        DeclareLaunchArgument('rviz_config', default_value=[
            LaunchConfiguration('app_dir'), '/config/teleoperation.rviz']),
    ]
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
