#!/usr/bin/env python3
"""Convert a URDF into a MuJoCo model (MJCF) laid out like a MuJoCo Menagerie model.

    urdf_to_mjcf.py <robot.urdf | robot.urdf.xacro> <out_dir> [--name NAME] [--xacro-arg key:=value ...]
                    [--fix-joint JOINT ...]

Writes into <out_dir>:
    <name>.xml   the robot: one body per URDF link, a position actuator per joint, Menagerie-style defaults
    scene.xml    floor, light and sky, including <name>.xml (the file ohrc_mujoco.py loads)
    assets/      the meshes of the URDF (DAE meshes are converted to OBJ, which MuJoCo can load)

--fix-joint turns a joint into a fixed one, e.g. the joints of a gripper that is only carried (its mass and
looks are kept, but it is not actuated).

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


def copy_meshes(urdf, urdf_dir, assets_dir):
    """Copy the meshes of the URDF into assets_dir and point the URDF at their new names."""
    os.makedirs(assets_dir, exist_ok=True)
    copied = {}  # source path -> asset name
    for mesh in urdf.iter('mesh'):
        src = os.path.realpath(resolve_mesh(mesh.get('filename'), urdf_dir))
        if src not in copied:
            stem, ext = os.path.splitext(os.path.basename(src))
            ext = ext.lower()
            # Meshes of different folders may share a file name (e.g. visual/link1.stl and collision/link1.stl).
            name, i = stem, 1
            while f'{name}{".obj" if ext == ".dae" else ext}' in copied.values():
                name, i = f'{stem}_{i}', i + 1
            if ext == '.dae':
                import trimesh
                trimesh.load(src, force='mesh').export(os.path.join(assets_dir, f'{name}.obj'))
                copied[src] = f'{name}.obj'
            elif ext in ('.stl', '.obj'):
                shutil.copyfile(src, os.path.join(assets_dir, f'{name}{ext}'))
                copied[src] = f'{name}{ext}'
            else:
                raise RuntimeError(f'Unsupported mesh format {src}')
        mesh.set('filename', copied[src])
    return copied


def load_urdf(path, xacro_args):
    if path.endswith('.xacro'):
        import xacro
        mappings = dict(arg.split(':=', 1) for arg in xacro_args)
        return ET.fromstring(xacro.process_file(path, mappings=mappings).toxml())
    return ET.parse(path).getroot()


def convert(urdf_path, out_dir, name, xacro_args=(), force=False, fixed_joints=()):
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
            joint.set('type', 'fixed')
            for tag in ('limit', 'mimic', 'axis', 'dynamics', 'safety_controller'):
                for el in joint.findall(tag):
                    joint.remove(el)
    missing = set(fixed_joints) - {j.get('name') for j in urdf.findall('joint')}
    if missing:
        raise RuntimeError(f'Joints to fix not found in the URDF: {sorted(missing)}')
    limits = {j.get('name'): j.find('limit') for j in urdf.iter('joint') if j.get('type') in ('revolute', 'prismatic')}

    assets_dir = os.path.abspath(os.path.join(out_dir, 'assets'))
    copy_meshes(urdf, os.path.dirname(os.path.abspath(urdf_path)), assets_dir)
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
    for mesh in model.find('asset').iter('mesh'):
        mesh.attrib.pop('content_type', None)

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
    parser.add_argument('--fix-joint', action='append', default=[], metavar='JOINT',
                        help='make this joint fixed (repeat for several joints)')
    parser.add_argument('--force', action='store_true', help='overwrite an existing <name>.xml')
    args = parser.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    name = args.name or os.path.basename(os.path.normpath(args.out_dir))
    try:
        print(f'Wrote {convert(args.urdf, args.out_dir, name, args.xacro_arg, args.force, args.fix_joint)}')
    except RuntimeError as e:
        sys.exit(str(e))


if __name__ == '__main__':
    main()
