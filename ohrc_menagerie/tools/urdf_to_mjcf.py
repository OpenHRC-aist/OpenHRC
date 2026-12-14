#!/usr/bin/env python3
"""Convert a URDF into a MuJoCo model (MJCF) laid out like a MuJoCo Menagerie model.

    urdf_to_mjcf.py <robot.urdf | robot.urdf.xacro> <out_dir> [--name NAME] [--xacro-arg key:=value ...]
                    [--fix-joint JOINT[=ANGLE] ...]

Writes into <out_dir>:
    <name>.xml   the robot: one body per URDF link, a position actuator per joint, Menagerie-style defaults
    scene.xml    floor, light and sky, including <name>.xml (the file ohrc_mujoco.py loads)
    assets/      the meshes of the URDF (DAE meshes are converted to OBJ, which MuJoCo can load, a visual one split
                 in one OBJ per material so that it keeps its colours; this needs the assimp command line tool)

--fix-joint turns a joint into a fixed one, e.g. the joints of a gripper that is only carried (its mass and
looks are kept, but it is not actuated). JOINT=ANGLE fixes it at that position (rad or m, e.g. a closed gripper)
instead of 0.

The result is a starting point: it loads and holds its pose, but the actuator gains, joint damping and
armature are generic. Tune them in <name>.xml (see README.md, "Adding a robot"). The script refuses to
overwrite an existing <name>.xml unless --force is given, so hand-tuned models are not lost.
"""
import argparse
import os
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

SCENE = """<mujoco model="{name} scene">
  <include file="{name}.xml"/>

  <statistic center="0.2 0 0.4" extent="1"/>

  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <rgba haze="0.15 0.25 0.35 1"/>
    <global azimuth="120" elevation="-20"/>
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3"
      markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>

  <worldbody>
    <light pos="0 0 1.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>
  </worldbody>
</mujoco>
"""


def resolve_mesh(filename, urdf_dir):
    """Absolute path of a URDF mesh filename (package://, file:// or relative to the URDF)."""
    if filename.startswith('package://'):
        from ament_index_python.packages import get_package_share_directory
        package, _, rel = filename[len('package://'):].partition('/')
        return os.path.join(get_package_share_directory(package), rel)
    if filename.startswith('file://'):
        return filename[len('file://'):]
    return os.path.join(urdf_dir, filename)


def dae_parts(src):
    """
    The meshes of a DAE (Collada) file, one per material: [(trimesh mesh, material name, rgba)].

    MuJoCo cannot read DAE. The file is read with the assimp command line tool, the library RViz uses, and
    turned back to the file's own up axis (assimp turns Z_UP files to Y up), so the parts sit as in RViz.
    """
    import re
    import subprocess
    import trimesh
    if not shutil.which('assimp'):
        raise RuntimeError(f'{src}: DAE meshes need the assimp command line tool (sudo apt install assimp-utils).')
    with tempfile.TemporaryDirectory() as tmp:
        obj = os.path.join(tmp, 'mesh.obj')
        subprocess.run(['assimp', 'export', src, obj], check=True, capture_output=True)
        scene = trimesh.load(obj, force='scene')
    with open(src, errors='ignore') as f:
        up = re.search(r'<up_axis>\s*(\w+)\s*</up_axis>', f.read())
    up = up.group(1) if up else 'Y_UP'
    if up == 'Z_UP':
        to_file = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
    elif up == 'Y_UP':
        to_file = np.eye(4)
    else:
        raise RuntimeError(f'{src}: unsupported Collada up axis {up}')
    parts = []
    for material, mesh in scene.geometry.items():
        mesh = mesh.copy()
        mesh.apply_transform(to_file)
        rgba = getattr(getattr(mesh.visual, 'material', None), 'diffuse', None)
        rgba = np.array(rgba, float) / 255 if rgba is not None else np.array([0.5, 0.5, 0.5, 1])
        parts.append((mesh, material, rgba))
    return parts


def copy_meshes(urdf, urdf_dir, assets_dir):
    """
    Copy the meshes of the URDF into assets_dir and point the URDF at their new names.

    A visual DAE mesh is split in one OBJ per material (MuJoCo keeps one colour per mesh), each in its own
    <visual>. Returns {asset name without extension: (material name, rgba)} for those parts.
    """
    import copy
    os.makedirs(assets_dir, exist_ok=True)
    copied = {}  # (source path, visual) -> [asset file names]
    colors = {}
    stems = set()

    def unique(stem):
        # Meshes of different folders may share a file name (e.g. visual/base.dae and collision/base.stl), and
        # MuJoCo names a mesh after its file name without extension.
        name, i = stem, 1
        while name in stems:
            name, i = f'{stem}_{i}', i + 1
        stems.add(name)
        return name

    for link in urdf.findall('link'):
        for kind in ('visual', 'collision'):
            for el in link.findall(kind):
                mesh = el.find('geometry/mesh')
                if mesh is None:
                    continue
                src = os.path.realpath(resolve_mesh(mesh.get('filename'), urdf_dir))
                stem, ext = os.path.splitext(os.path.basename(src))
                ext = ext.lower()
                key = (src, kind == 'visual')
                if key not in copied:
                    if ext == '.dae':
                        import trimesh
                        parts = dae_parts(src)
                        if kind == 'visual' and len(parts) > 1:
                            names = [unique(f'{stem}_{i}') for i in range(len(parts))]
                        else:  # one mesh (collision meshes keep no colours)
                            names = [unique(stem)]
                            parts = [(trimesh.util.concatenate([p[0] for p in parts]),) + parts[0][1:]]
                        for name, (part, material, rgba) in zip(names, parts):
                            with open(os.path.join(assets_dir, f'{name}.obj'), 'w') as f:
                                f.write(trimesh.exchange.obj.export_obj(part, include_color=False,
                                                                        include_texture=False))
                            if kind == 'visual':
                                colors[name] = (material, rgba)
                        copied[key] = [f'{name}.obj' for name in names]
                    elif ext in ('.stl', '.obj'):
                        name = unique(stem)
                        shutil.copyfile(src, os.path.join(assets_dir, f'{name}{ext}'))
                        copied[key] = [f'{name}{ext}']
                    else:
                        raise RuntimeError(f'Unsupported mesh format {src}')
                files = copied[key]
                mesh.set('filename', files[0])
                position = list(link).index(el)
                for i, filename in enumerate(files[1:], 1):
                    part = copy.deepcopy(el)
                    part.find('geometry/mesh').set('filename', filename)
                    link.insert(position + i, part)
    return colors


def rpy_to_matrix(rpy):
    r, p, y = rpy
    rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def matrix_to_rpy(m):
    return np.array([np.arctan2(m[2, 1], m[2, 2]), np.arcsin(np.clip(-m[2, 0], -1, 1)), np.arctan2(m[1, 0], m[0, 0])])


def fixed_origin(xyz, rpy, joint_type, axis, position):
    """Origin (xyz, rpy) of a joint fixed at position: its motion is folded into the origin."""
    xyz, rpy, axis = np.array(xyz, float), np.array(rpy, float), np.array(axis, float) / np.linalg.norm(axis)
    rot = rpy_to_matrix(rpy)
    if joint_type == 'prismatic':
        return xyz + rot @ axis * position, rpy
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    rodrigues = np.eye(3) + np.sin(position) * k + (1 - np.cos(position)) * k @ k
    return xyz, matrix_to_rpy(rot @ rodrigues)


def fix_joint(joint, position=0.0):
    """Make a URDF joint (ElementTree) fixed at position."""
    if position:
        origin = joint.find('origin')
        if origin is None:
            origin = ET.SubElement(joint, 'origin')
        axis = joint.find('axis')
        xyz, rpy = fixed_origin(origin.get('xyz', '0 0 0').split(), origin.get('rpy', '0 0 0').split(),
                                joint.get('type'), (axis.get('xyz') if axis is not None else '1 0 0').split(), position)
        origin.set('xyz', ' '.join(f'{v:.9g}' for v in xyz))
        origin.set('rpy', ' '.join(f'{v:.9g}' for v in rpy))
    joint.set('type', 'fixed')
    for tag in ('limit', 'mimic', 'axis', 'dynamics', 'safety_controller'):
        for el in joint.findall(tag):
            joint.remove(el)


def load_urdf(path, xacro_args):
    if path.endswith('.xacro'):
        import xacro
        mappings = dict(arg.split(':=', 1) for arg in xacro_args)
        return ET.fromstring(xacro.process_file(path, mappings=mappings).toxml())
    return ET.parse(path).getroot()


def convert(urdf_path, out_dir, name, xacro_args=(), force=False, fixed_joints=None):
    """fixed_joints: {joint name: position} of the URDF joints to make fixed."""
    fixed_joints = fixed_joints or {}
    robot_file = os.path.join(out_dir, f'{name}.xml')
    if os.path.exists(robot_file) and not force:
        raise RuntimeError(f'{robot_file} exists (it may be hand-tuned); use --force to overwrite it.')
    urdf = load_urdf(urdf_path, xacro_args)

    # Only the kinematic and inertial model is converted.
    for tag in ('ros2_control', 'gazebo', 'transmission'):
        for el in urdf.findall(tag):
            urdf.remove(el)
    for joint in urdf.findall('joint'):
        if joint.get('name') in fixed_joints:
            fix_joint(joint, fixed_joints[joint.get('name')])
    missing = set(fixed_joints) - {j.get('name') for j in urdf.findall('joint')}
    if missing:
        raise RuntimeError(f'Joints to fix not found in the URDF: {sorted(missing)}')
    limits = {j.get('name'): j.find('limit') for j in urdf.iter('joint') if j.get('type') in ('revolute', 'prismatic')}

    assets_dir = os.path.abspath(os.path.join(out_dir, 'assets'))
    colors = copy_meshes(urdf, os.path.dirname(os.path.abspath(urdf_path)), assets_dir)
    # Keep the visual meshes and every link (fixed links such as the flange become bodies, not fused).
    mj = ET.Element('mujoco')
    ET.SubElement(mj, 'compiler', meshdir=assets_dir, discardvisual='false', fusestatic='false',
                  balanceinertia='true')
    urdf.insert(0, mj)

    with tempfile.TemporaryDirectory() as tmp:
        tmp_urdf = os.path.join(tmp, f'{name}.urdf')
        ET.ElementTree(urdf).write(tmp_urdf)
        tmp_xml = os.path.join(tmp, f'{name}.xml')
        mujoco.mj_saveLastXML(tmp_xml, mujoco.MjModel.from_xml_path(tmp_urdf))
        model = ET.parse(tmp_xml).getroot()

    model.set('model', name)
    compiler = model.find('compiler')
    for attr in list(compiler.attrib):
        del compiler.attrib[attr]
    compiler.set('angle', 'radian')
    compiler.set('meshdir', 'assets')
    compiler.set('autolimits', 'true')
    option = model.find('option')
    if option is None:
        option = ET.Element('option')
        model.insert(1, option)
    option.set('integrator', 'implicitfast')

    # Menagerie-style defaults: visual geoms do not collide (group 2), collision geoms are hidden (group 3).
    default = model.find('default')
    if default is not None:
        model.remove(default)
    default = ET.Element('default')
    model.insert(2, default)
    robot_class = ET.SubElement(default, 'default', {'class': name})
    ET.SubElement(robot_class, 'joint', armature='0.1', damping='1', frictionloss='0.1')
    ET.SubElement(robot_class, 'position', kp='500', dampratio='1')
    ET.SubElement(ET.SubElement(robot_class, 'default', {'class': 'visual'}), 'geom',
                  type='mesh', contype='0', conaffinity='0', group='2')
    ET.SubElement(ET.SubElement(robot_class, 'default', {'class': 'collision'}), 'geom',
                  type='mesh', group='3')

    worldbody = model.find('worldbody')
    for body in worldbody.findall('body'):
        body.set('childclass', name)
    for geom in worldbody.iter('geom'):
        visual = geom.get('contype') == '0' and geom.get('conaffinity') == '0'
        for attr in ('type', 'contype', 'conaffinity', 'group', 'density'):
            geom.attrib.pop(attr, None)
        geom.set('class', 'visual' if visual else 'collision')
    # The joint dynamics of the URDF (often placeholders) are replaced by the class defaults, the torque
    # limits by the actuator forcerange.
    for joint in worldbody.iter('joint'):
        for attr in ('damping', 'frictionloss', 'armature', 'actuatorfrcrange'):
            joint.attrib.pop(attr, None)
        if joint.get('pos') == '0 0 0':
            del joint.attrib['pos']
    asset = model.find('asset')
    for mesh in asset.iter('mesh'):
        mesh.attrib.pop('content_type', None)
    # Colours of the DAE parts, as Menagerie-style materials (one per DAE material and colour).
    materials = {}  # rgba string -> material name
    for material, rgba in (colors[name] for name in sorted(colors)):
        rgba = ' '.join(f'{v:.3g}' for v in rgba)
        if rgba not in materials:
            material_name, n = material, 1
            while material_name in materials.values():
                material_name, n = f'{material}_{n}', n + 1
            materials[rgba] = material_name
            asset.insert(len(materials) - 1, ET.Element('material', name=material_name, rgba=rgba))
    for geom in worldbody.iter('geom'):
        if geom.get('mesh') in colors:
            geom.attrib.pop('rgba', None)
            geom.set('material', materials[' '.join(f'{v:.3g}' for v in colors[geom.get('mesh')][1])])

    # MuJoCo ignores contacts between a body and its parent, except when the parent is welded to the world.
    # The first moving link (e.g. a shoulder turning in its base) would then collide with its base all the time.
    excludes = []

    def find_excludes(body, static):
        for child in body.findall('body'):
            moving = child.find('joint') is not None or child.find('freejoint') is not None
            if moving and static and body is not worldbody:
                excludes.append((body.get('name'), child.get('name')))
            find_excludes(child, static and not moving)

    find_excludes(worldbody, True)
    if excludes:
        contact = ET.SubElement(model, 'contact')
        for parent, child in excludes:
            ET.SubElement(contact, 'exclude', body1=parent, body2=child)

    actuator = ET.SubElement(model, 'actuator')
    for joint in worldbody.iter('joint'):
        joint_name = joint.get('name')
        attrs = {'name': joint_name, 'joint': joint_name}
        limit = limits.get(joint_name)
        if limit is not None:
            if limit.get('effort'):
                attrs['forcerange'] = f'-{limit.get("effort")} {limit.get("effort")}'
            if joint.get('range'):
                attrs['ctrlrange'] = joint.get('range')
        ET.SubElement(actuator, 'position', attrs)

    ET.indent(model, space='  ')
    ET.ElementTree(model).write(robot_file)
    with open(os.path.join(out_dir, 'scene.xml'), 'w') as f:
        f.write(SCENE.format(name=name))

    mujoco.MjModel.from_xml_path(os.path.join(out_dir, 'scene.xml'))  # check that the result loads
    return robot_file


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('urdf', help='URDF or xacro file')
    parser.add_argument('out_dir', help='model directory, e.g. ohrc_menagerie/models/ufactory_xarm6')
    parser.add_argument('--name', help='model name (default: name of out_dir)')
    parser.add_argument('--xacro-arg', action='append', default=[], metavar='KEY:=VALUE')
    parser.add_argument('--fix-joint', action='append', default=[], metavar='JOINT[=ANGLE]',
                        help='make this joint fixed, at ANGLE if given (repeat for several joints)')
    parser.add_argument('--force', action='store_true', help='overwrite an existing <name>.xml')
    args = parser.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    name = args.name or os.path.basename(os.path.normpath(args.out_dir))
    fixed_joints = {joint: float(angle or 0) for joint, _, angle in (arg.partition('=') for arg in args.fix_joint)}
    try:
        print(f'Wrote {convert(args.urdf, args.out_dir, name, args.xacro_arg, args.force, fixed_joints)}')
    except RuntimeError as e:
        sys.exit(str(e))


if __name__ == '__main__':
    main()
