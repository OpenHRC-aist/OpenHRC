# ohrc_menagerie

MuJoCo models of the OpenHRC robots that are not in [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie). They follow the Menagerie layout, so the simulation launch files of `ohrc_hw_config` (through `config/ohrc_mujoco.py`) use them the same way as Menagerie models. A model in this package is used before the Menagerie model with the same folder name.

| Model | Robot | Source | License |
|---|---|---|---|
| `models/ufactory_xarm6` | UFACTORY xArm6 | `xarm_description` ([xarm_ros2](https://github.com/xArm-Developer/xarm_ros2) `ac736c9`, branch humble) | BSD-3-Clause ([LICENSE](models/ufactory_xarm6/LICENSE)) |
| `models/kinova_gen3_lite` | Kinova Gen3 Lite (6 DoF, gripper fixed closed) | `kortex_description` 0.2.3 ([ros2_kortex](https://github.com/Kinovarobotics/ros2_kortex)) | BSD ([LICENSE](models/kinova_gen3_lite/LICENSE): full text still to be added) |
| `models/universal_robots_ur5` | Universal Robots UR5 (CB3) | `ur_description` 2.16.0 ([Universal_Robots_ROS2_Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description)) | BSD-3-Clause ([LICENSE](models/universal_robots_ur5/LICENSE)) |
| `models/universal_robots_ur3` | Universal Robots UR3 (CB3) | `ur_description` 2.16.0 | BSD-3-Clause ([LICENSE](models/universal_robots_ur3/LICENSE)) |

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

   Joints that should not be actuated, such as the joints of a gripper that is only carried, can be made fixed with `--fix-joint <joint>`, or `--fix-joint <joint>=<position>` to fix it somewhere other than 0 (the Gen3 Lite gripper is fixed closed). Pass the same joints and positions as `fixed_joints` to `ohrc_mujoco.get_robot_description` in the launch file, so they are fixed the same way in the URDF (RViz).

   It copies the meshes into `assets/`, keeps every link as a body, splits the geoms into visual (group 2) and collision (group 3) classes, and adds a position actuator per joint with the URDF torque limit. The result loads and holds its pose, but with generic gains.

   DAE (Collada) meshes, which MuJoCo cannot read, are converted to OBJ with the `assimp` command line tool (`sudo apt install assimp-utils`), the library RViz uses. A visual DAE mesh is split into one OBJ per material, so the model keeps the colours (the UR models). The converter also excludes contacts between the first moving link and the link it turns in when that link is fixed to the world: MuJoCo does not skip those parent-child contacts, and overlapping collision meshes would jam the joint (the UR shoulder).

2. Tune `<robot>.xml` by hand, and note what you changed in a comment at its top. Group the joints in classes by motor size (repeated torque limits in the URDF), and start from a similar Menagerie arm of the same maker: the xArm6 uses the classes of the Menagerie xArm7, the UR5 those of the UR5e. Without one, start from the datasheet, or scale a related arm by the torque limits (the UR3 from the UR5e). Then check it with:

   ```bash
   python3 tools/check_model.py models/ufactory_xarm6 --pose 0 -0.6 -1.0 0 0.8 0   # e.g. initIKAngle of the hw_config
   ```

   It checks that the model:
   - parses as plain XML: ohrc_mujoco.py edits the model with ElementTree, which is stricter than MuJoCo (e.g. no `--` inside comments),
   - compiles with the MuJoCo version of mujoco_ros2_control (`/opt/ros/humble/opt/mujoco_vendor/bin/compile`),
   - has a plausible total mass (compare with the datasheet),
   - holds the pose against gravity with a small error, without saturating its actuators, and with no contacts,
   - follows a ramp of each joint smoothly, without overshoot. A position actuator lags by about `velocity * kv / kp` (0.1 s with `kv = kp / 10`, 0.2 s for the UR models with the `kv = kp / 5` of the Menagerie UR5e). A contact with `world` in the ramp means the test motion hit the floor: ramp the other way with `--ramp -0.4`.

3. Add `LICENSE` and a row to the table above.

4. In `ohrc_hw_config/config/<robot>/sim/`, add `<robot>_sim_control.launch.py` (copy `xarm6/sim/xarm6_sim_control.launch.py` and set `MODEL_DIR`, `ROBOT_FILE`, `JOINT_MAP`, the xacro file and the same xacro arguments as for the conversion), `<robot>_sim_controllers.yaml` and `<robot>_sim_hw_config.yaml` (`publisher: "Position"`). Then `robot:=<robot>_sim` works with the OpenHRC launch files.

`urdf_to_mjcf.py` refuses to overwrite an existing `<robot>.xml` unless `--force` is given, so hand-tuned models are not lost.
