# Simulates any combination of robots in one world, each robot in its own namespace.
#
#   ros2 launch ohrc_hw_config multi_robot_sim.launch.py robots:="[fr3, panda]"
#
# A robot <r> is supported when config/<r>/<r>_sim_control.launch.py defines get_sim_robot(), returning
#   backend:          'gz' (Gazebo Sim with gz_ros2_control) or 'mock' (ros2_control mock hardware, RViz only)
#   description:      URDF string with the ros2_control tags and controllers file of the simulation
#   controllers:      controllers to spawn
#   resource_paths:   (gz) paths Gazebo needs to resolve package:// meshes
#   controllers_file: (mock) ros2_control controllers file
#
# Each robot gets /<ns>/controller_manager, /<ns>/joint_states, /<ns>/robot_description (links prefixed with
# <ns>/) and a static TF world -> <ns>/<root link>. Robots are lined up along the world y axis, the first one
# on the left (+y). Start OpenHRC with the same robot list, e.g.
#   ros2 launch ohrc_teleoperation ohrc_teleoperation.launch.py robot:="[fr3, panda]"
import os
import tempfile
import xml.dom.minidom

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext, LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.launch_description_sources import load_python_launch_file_as_module
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def parse_list(value):
    value = yaml.safe_load(value) if value else None
    if value is None:
        return []
    return [str(v).strip('/') for v in (value if isinstance(value, list) else [value])]


def default_namespaces(robots):
    """Robot name as namespace, numbered if the robot appears more than once ([fr3, fr3] -> [fr3_0, fr3_1]).

    ohrc_control.launch.py uses the same rule for robot:="[...]".
    """
    count = {}
    namespaces = []
    for robot in robots:
        if robots.count(robot) == 1:
            namespaces.append(robot)
        else:
            namespaces.append(f'{robot}_{count.get(robot, 0)}')
            count[robot] = count.get(robot, 0) + 1
    return namespaces


def load_sim_robot(robot):
    path = os.path.join(get_package_share_directory('ohrc_hw_config'), 'config', robot, f'{robot}_sim_control.launch.py')
    if not os.path.isfile(path):
        raise RuntimeError(f'No simulation for robot "{robot}" ({path} not found).')
    module = load_python_launch_file_as_module(path)
    if not hasattr(module, 'get_sim_robot'):
        raise RuntimeError(f'{path} does not define get_sim_robot(); "{robot}" is not supported by multi_robot_sim.')
    return module.get_sim_robot()


class _MergingLoader(yaml.SafeLoader):
    """YAML loader merging duplicated mapping keys (e.g. several '/**:' sections) like the ROS 2 parameter parser."""


def _construct_merged_mapping(loader, node):
    mapping = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=True)
        value = loader.construct_object(value_node, deep=True)
        if isinstance(mapping.get(key), dict) and isinstance(value, dict):
            mapping[key].update(value)
        else:
            mapping[key] = value
    return mapping


_MergingLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _construct_merged_mapping)


def get_node_parameters(path):
    """{node name: parameters} of a ros2_control controllers file, ignoring its namespaces / wildcards."""
    with open(path) as f:
        config = yaml.load(f, Loader=_MergingLoader) or {}
    nodes = {}

    def walk(tree, names):
        for key, value in tree.items():
            if key == 'ros__parameters':
                nodes.setdefault(names[-1], {}).update(value)
            elif isinstance(value, dict):
                walk(value, names + [n for n in str(key).split('/') if n and n != '**'])
    walk(config, [])
    return nodes


def write_namespaced_params(files_by_ns):
    """Write one parameter file with the controllers of every robot under its namespace (/<ns>/<node>).

    gz_ros2_control (Humble) passes the parameter file of the first robot spawned as global ROS arguments of the
    whole Gazebo process, so all robots in Gazebo must share one file that holds the parameters of every robot.
    """
    params = {}
    for ns, path in files_by_ns.items():
        for node, node_params in get_node_parameters(path).items():
            params[f'/{ns}/{node}'] = {'ros__parameters': node_params}
    with tempfile.NamedTemporaryFile('w', prefix='ohrc_controllers_', suffix='.yaml', delete=False) as f:
        yaml.safe_dump(params, f)
        return f.name


def get_gz_plugins(doc):
    plugins = [plugin for plugin in doc.getElementsByTagName('plugin')
               if any(name in plugin.getAttribute('filename') for name in ('gz_ros2_control', 'ign_ros2_control'))]
    if not plugins:
        raise RuntimeError('No gz_ros2_control plugin found in the robot description.')
    return plugins


def get_gz_controllers_file(doc):
    for plugin in get_gz_plugins(doc):
        for parameters in plugin.getElementsByTagName('parameters'):
            return parameters.firstChild.data.strip()
    raise RuntimeError('No <parameters> of the gz_ros2_control plugin found in the robot description.')


def set_gz_namespace(doc, ns, controllers_file):
    """Run the robot's gz_ros2_control controller_manager in /<ns> with the given controllers file."""
    for plugin in get_gz_plugins(doc):
        for parameters in plugin.getElementsByTagName('parameters'):
            parameters.firstChild.data = controllers_file
        for ros in plugin.getElementsByTagName('ros'):
            plugin.removeChild(ros)
        ros = doc.createElement('ros')
        namespace = doc.createElement('namespace')
        namespace.appendChild(doc.createTextNode('/' + ns))
        ros.appendChild(namespace)
        plugin.appendChild(ros)


def get_root_link(doc):
    robot = doc.documentElement
    links = [link.getAttribute('name') for link in robot.getElementsByTagName('link') if link.parentNode == robot]
    children = {child.getAttribute('link') for joint in robot.getElementsByTagName('joint') if joint.parentNode == robot
                for child in joint.getElementsByTagName('child')}
    roots = [link for link in links if link not in children]
    if len(roots) != 1:
        raise RuntimeError(f'Robot description must have exactly one root link (found {roots}).')
    return roots[0]


def prefix_links(doc, prefix):
    """Prefix all link names (not joint names) as OpenHRC expects <ns>/<link> for namespaced robots."""
    doc = xml.dom.minidom.parseString(doc.toxml())
    robot = doc.documentElement
    for link in robot.getElementsByTagName('link'):
        if link.parentNode == robot:
            link.setAttribute('name', prefix + link.getAttribute('name'))
    for joint in robot.getElementsByTagName('joint'):
        if joint.parentNode != robot:
            continue
        for tag in ('parent', 'child'):
            for element in joint.getElementsByTagName(tag):
                element.setAttribute('link', prefix + element.getAttribute('link'))
    return doc


def launch_setup(context: LaunchContext):
    robots = parse_list(LaunchConfiguration('robots').perform(context))
    if not robots:
        raise RuntimeError('No robots given, e.g. robots:="[fr3, panda]"')
    namespaces = parse_list(LaunchConfiguration('ns').perform(context)) or default_namespaces(robots)
    if len(namespaces) != len(robots) or len(set(namespaces)) != len(namespaces) or '' in namespaces:
        raise RuntimeError(f'ns must give one unique, non-empty namespace per robot: robots={robots}, ns={namespaces}')
    spacing = float(LaunchConfiguration('spacing').perform(context))

    sims = [load_sim_robot(robot) for robot in robots]
    docs = [xml.dom.minidom.parseString(sim['description']) for sim in sims]
    gz_controllers_file = write_namespaced_params(
        {ns: get_gz_controllers_file(doc) for ns, sim, doc in zip(namespaces, sims, docs) if sim['backend'] == 'gz'})

    actions = []
    resource_paths = []
    use_gz = False
    for i, (robot, ns, sim, doc) in enumerate(zip(robots, namespaces, sims, docs)):
        y = ((len(robots) - 1) / 2.0 - i) * spacing
        root_link = get_root_link(doc)

        if sim['backend'] == 'gz':
            use_gz = True
            set_gz_namespace(doc, ns, gz_controllers_file)
            resource_paths += [p for p in sim.get('resource_paths', []) if p not in resource_paths]
            # Gazebo gets the original link names (a 'world' root link anchors the model); ROS gets <ns>/<link>.
            start = Node(
                package='ros_gz_sim',
                executable='create',
                arguments=['-string', doc.toxml(), '-name', ns, '-y', str(y)],
                output='screen',
            )
        elif sim['backend'] == 'mock':
            start = Node(
                package='controller_manager',
                executable='ros2_control_node',
                namespace=ns,
                parameters=[{'robot_description': doc.toxml()},
                            write_namespaced_params({ns: sim['controllers_file']})],
                output='both',
            )
        else:
            raise RuntimeError(f'Unknown simulation backend {sim["backend"]} of {robot}')

        spawner = Node(
            package='controller_manager',
            executable='spawner',
            arguments=sim['controllers'] + ['-c', f'/{ns}/controller_manager', '--controller-manager-timeout', '30'],
            output='screen',
        )
        # Controllers are spawned once the robot is in Gazebo / the mock controller_manager is running.
        if sim['backend'] == 'gz':
            handler = OnProcessExit(target_action=start, on_exit=[spawner])
        else:
            handler = OnProcessStart(target_action=start, on_start=[spawner])

        actions += [
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                namespace=ns,
                output='both',
                parameters=[{'robot_description': prefix_links(doc, ns + '/').toxml()}],
            ),
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='world_to_' + ns,
                arguments=['--y', str(y), '--frame-id', 'world', '--child-frame-id', f'{ns}/{root_link}'],
                output='log',
            ),
            start,
            RegisterEventHandler(handler),
        ]
        print(f'[multi_robot_sim] {robot} in /{ns} ({sim["backend"]}), y = {y:.2f}')

    if use_gz:
        # Gazebo Fortress (Humble) reads IGN_*, Gazebo Harmonic (Jazzy) reads GZ_*.
        actions = [
            AppendEnvironmentVariable(var, path)
            for var in ('GZ_SIM_RESOURCE_PATH', 'IGN_GAZEBO_RESOURCE_PATH')
            for path in resource_paths
        ] + [
            IncludeLaunchDescription(
                PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
                launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items(),
            ),
            RegisterEventHandler(OnShutdown(on_shutdown=[
                ExecuteProcess(cmd=['pkill', '-SIGINT', '-f', 'gz sim|ign gazebo'],
                               name='gz_sim_graceful_shutdown'),
            ])),
        ] + actions
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', description='Robots to simulate, e.g. "[fr3, panda]" or "[fr3, fr3]"'),
        DeclareLaunchArgument('ns', default_value='',
                              description='Namespace per robot, e.g. "[left, right]". Default: robot names '
                                          '(numbered if a robot appears more than once, e.g. fr3_0, fr3_1)'),
        DeclareLaunchArgument('spacing', default_value='0.8',
                              description='Distance [m] between neighbouring robots along the world y axis'),
        DeclareLaunchArgument('gz_args', default_value='empty.sdf -r',
                              description='Extra args to be forwarded to gazebo'),
        OpaqueFunction(function=launch_setup),
    ])
