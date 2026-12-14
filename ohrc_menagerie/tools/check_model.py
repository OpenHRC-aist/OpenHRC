#!/usr/bin/env python3
"""Check an ohrc_menagerie model before using it (see README.md, "Adding a robot").

    check_model.py <model_dir> [--pose Q1 Q2 ...] [--speed RAD_PER_S] [--compile PATH]

Runs, on <model_dir>/scene.xml:
    xml      every file parses as plain XML (ohrc_mujoco.py reads the model with ElementTree, stricter than MuJoCo)
    compile  the model compiles with the MuJoCo of mujoco_ros2_control (its bin/compile), if found
    mass     total mass of the robot, to compare with the datasheet
    hold     holds --pose (e.g. initIKAngle of the hw_config) for 3 s: joint error, peak actuator force as a
             share of its forcerange, and contacts (self-collisions at rest)
    ramp     moves each joint alone by --ramp from --pose at --speed and back: tracking lag, overshoot, peak force
             and contacts (a contact with the world means the test motion hit the floor: try --ramp -0.4)

Tuning targets (as for the xArm6 and the Gen3 Lite): hold error of a few mrad, peak force well below 100 %,
no contacts, lag about speed * kv / kp, overshoot of a few mrad at most.
"""
import argparse
import glob
import os
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

VENDOR_COMPILE = '/opt/ros/humble/opt/mujoco_vendor/bin/compile'


def check_xml(model_dir):
    for path in sorted(glob.glob(os.path.join(model_dir, '*.xml'))):
        try:
            ET.parse(path)
        except ET.ParseError as e:
            return f'FAIL {os.path.basename(path)}: {e}'
    return 'ok'


def check_compile(scene, compile_bin):
    if not os.path.exists(compile_bin):
        return f'skipped ({compile_bin} not found)'
    with tempfile.TemporaryDirectory() as tmp:
        # A new output name: compile asks before overwriting a file, and stdin is closed so it can never wait.
        out = subprocess.run([compile_bin, scene, os.path.join(tmp, 'out.mjb')], stdin=subprocess.DEVNULL,
                             capture_output=True, text=True, timeout=120)
    return 'ok' if out.returncode == 0 else f'FAIL {out.stdout.strip()} {out.stderr.strip()}'


def actuated(model):
    """(actuator ids, joint qpos addresses, joint dof addresses) of the actuators on single hinge/slide joints."""
    acts = [a for a in range(model.nu) if model.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT]
    joints = [model.actuator_trnid[a, 0] for a in acts]
    return acts, [model.jnt_qposadr[j] for j in joints], [model.jnt_dofadr[j] for j in joints]


def settle(model, data, pose, seconds):
    acts, qadr, _ = actuated(model)
    mujoco.mj_resetData(model, data)
    data.qpos[qadr] = pose
    data.ctrl[acts] = pose
    mujoco.mj_forward(model, data)
    peak = np.zeros(len(acts))
    ncon = 0
    for _ in range(int(seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)
        peak = np.maximum(peak, np.abs(data.actuator_force[acts]))
        ncon = max(ncon, data.ncon)
    return peak, ncon


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('model_dir')
    parser.add_argument('--pose', type=float, nargs='+', help='joint positions (default: all zero)')
    parser.add_argument('--speed', type=float, default=0.5, help='ramp speed in rad/s (default 0.5)')
    parser.add_argument('--ramp', type=float, default=0.4, help='ramp distance in rad (default 0.4)')
    parser.add_argument('--compile', default=VENDOR_COMPILE, help='MuJoCo compile binary')
    args = parser.parse_args()

    scene = os.path.join(os.path.abspath(args.model_dir), 'scene.xml')
    print(f'xml      {check_xml(args.model_dir)}')
    print(f'compile  {check_compile(scene, args.compile)}')
    model = mujoco.MjModel.from_xml_path(scene)
    model.opt.timestep = 0.001  # as in ohrc_mujoco.py
    data = mujoco.MjData(model)
    acts, qadr, dadr = actuated(model)
    names = [model.actuator(a).name for a in acts]
    pose = np.array(args.pose if args.pose else np.zeros(len(acts)), float)
    if len(pose) != len(acts):
        sys.exit(f'--pose needs {len(acts)} values ({", ".join(names)})')
    robot = [b for b in range(1, model.nbody) if model.body_parentid[b] == 0 and model.body_subtreemass[b] > 0]
    print(f'mass     {sum(model.body_subtreemass[b] for b in robot):.2f} kg')

    forcerange = np.where(model.actuator_forcelimited[acts], model.actuator_forcerange[acts, 1], np.inf)
    peak, ncon = settle(model, data, pose, 3.0)
    error = (data.ctrl[acts] - data.qpos[qadr]) * 1000
    print(f'hold     contacts {ncon}')
    print(f'  {"joint":<22}{"error mrad":>11}{"peak force":>12}{"of range":>10}')
    for i, name in enumerate(names):
        print(f'  {name:<22}{error[i]:>11.1f}{peak[i]:>12.1f}{100 * peak[i] / forcerange[i]:>9.0f}%')

    print(f'ramp     {args.speed} rad/s, {args.ramp} rad out and back, one joint at a time')
    print(f'  {"joint":<22}{"lag mrad":>11}{"overshoot":>12}{"peak":>10}  contacts')
    for i, name in enumerate(names):
        settle(model, data, pose, 0.5)
        start = data.qpos[qadr[i]]  # held position, with its sag
        sign = np.sign(args.ramp)
        steps = int(abs(args.ramp) / args.speed / model.opt.timestep)
        path = np.concatenate([np.linspace(0, args.ramp, steps), np.linspace(args.ramp, 0, steps), np.zeros(1000)])
        lag = over = peak = 0.0
        hits = set()
        for k, offset in enumerate(path):
            data.ctrl[acts[i]] = pose[i] + offset
            mujoco.mj_step(model, data)
            q = (data.qpos[qadr[i]] - start) * sign
            offset *= sign
            for c in data.contact[:data.ncon]:
                hits |= {model.body(model.geom_bodyid[c.geom1]).name, model.body(model.geom_bodyid[c.geom2]).name}
            peak = max(peak, abs(data.actuator_force[acts[i]]) / forcerange[i])
            if k < steps:
                lag = max(lag, offset - q)
            elif k >= 2 * steps:
                over = max(over, -q)  # past the start pose on the way back
        print(f'  {name:<22}{lag * 1000:>11.1f}{over * 1000:>12.1f}{100 * peak:>9.0f}%  {" ".join(sorted(hits)) or "-"}')


if __name__ == '__main__':
    main()
