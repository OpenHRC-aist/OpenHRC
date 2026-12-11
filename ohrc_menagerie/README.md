# ohrc_menagerie

MuJoCo models of the OpenHRC robots that are not in [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie). They follow the Menagerie layout, so the simulation launch files of `ohrc_hw_config` (through `config/ohrc_mujoco.py`) use them the same way as Menagerie models. A model in this package is used before the Menagerie model with the same folder name.

| Model | Robot | Source | License |
|---|---|---|---|
| `models/ufactory_xarm6` | UFACTORY xArm6 | `xarm_description` ([xarm_ros2](https://github.com/xArm-Developer/xarm_ros2) `ac736c9`, branch humble) | BSD-3-Clause ([LICENSE](models/ufactory_xarm6/LICENSE)) |
| `models/kinova_gen3_lite` | Kinova Gen3 Lite (6 DoF, gripper fixed) | `kortex_description` 0.2.3 ([ros2_kortex](https://github.com/Kinovarobotics/ros2_kortex)) | BSD ([LICENSE](models/kinova_gen3_lite/LICENSE): full text still to be added) |

## Layout of a model

```
models/<maker>_<robot>/
  <robot>.xml   the robot: bodies, joints, meshes and one position actuator per joint
  scene.xml     floor, light and sky, including <robot>.xml (ohrc_mujoco.py replaces the include)
  assets/       meshes
  LICENSE       license of the robot description the model was converted from
```

Requirements of `ohrc_mujoco.py`: one `position` actuator per joint (it publishes joint position commands), joint names matching the URDF (or a `JOINT_MAP` in the launch file), and no keyframe needed (it adds one at the initial pose of the URDF).

## Adding a robot

1. Convert its URDF (or xacro) with the conversion tool. Run it with the ROS workspace sourced, so `package://` mesh paths resolve:

   ```bash
   python3 tools/urdf_to_mjcf.py $(ros2 pkg prefix xarm_description)/share/xarm_description/urdf/xarm_device.urdf.xacro \
     models/ufactory_xarm6 --name xarm6 --xacro-arg dof:=6 --xacro-arg robot_type:=xarm --xacro-arg attach_to:=world
   ```

   Joints that should not be actuated, such as the joints of a gripper that is only carried, can be made fixed with `--fix-joint <joint>` (Gen3 Lite). Pass the same joints as `fixed_joints` to `ohrc_mujoco.get_robot_description` in the launch file, so they are fixed in the URDF too.

   It copies the meshes into `assets/` (DAE meshes are converted to OBJ), keeps every link as a body, splits the geoms into visual (group 2) and collision (group 3) classes, and adds a position actuator per joint with the URDF torque limit. The result loads and holds its pose, but with generic gains.

2. Tune `<robot>.xml` by hand, and note what you changed in a comment at its top. Start from a similar Menagerie arm. The xArm6 uses the joint classes of the Menagerie xArm7 (armature, damping, frictionloss, `kp`/`kv`, force limits for shoulder, elbow and wrist joints). Check that it:
   - loads with the MuJoCo version of mujoco_ros2_control: `/opt/ros/humble/opt/mujoco_vendor/bin/compile scene.xml /tmp/model.mjb`,
   - holds a typical pose against gravity without saturating its actuators, and has no contacts (`ncon`) at that pose,
   - parses as plain XML (`python3 -c "import xml.etree.ElementTree as ET; ET.parse('<robot>.xml')"`): ohrc_mujoco.py edits the model with ElementTree, which is stricter than MuJoCo (e.g. no `--` inside comments),
   - follows joint position commands smoothly. A position actuator lags by about `velocity * kv / kp` (0.1 s with the Menagerie gain ratio, as in the Menagerie Franka models).

3. Add `LICENSE` and a row to the table above.

4. In `ohrc_hw_config/config/<robot>/sim/`, add `<robot>_sim_control.launch.py` (copy `xarm6/sim/xarm6_sim_control.launch.py` and set `MODEL_DIR`, `ROBOT_FILE`, `JOINT_MAP` and the xacro file), `<robot>_sim_controllers.yaml` and `<robot>_sim_hw_config.yaml` (`publisher: "Position"`). Then `robot:=<robot>_sim` works with the OpenHRC launch files.

`urdf_to_mjcf.py` refuses to overwrite an existing `<robot>.xml` unless `--force` is given, so hand-tuned models are not lost.
