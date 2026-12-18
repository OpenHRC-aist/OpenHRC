## Universal Robots

### UR5 and UR3
 

```bash
ros2 launch ohrc_hw_config ur5_sim_control.launch.py   # or ur3_sim_control.launch.py
```

Then use robot:=ur5_sim (or ur3_sim) e.g.:

```bash
ros2 launch ohrc_teleoperation marker_teleoperation.launch.py robot:=ur5_sim
```

[### Gazebo (any UR type)]: # 


[The Gazebo simulation of `ur_simulation_gz` is installed automatically with OpenHRC and works for every UR type. The target robot type `UR_TYPE` needs to be chosen from `{ur3, ur5, ur10, ur3e, ur5e, ur7e, ur10e, ur12e, ur16e, ur8long, ur15, ur18, ur20, ur30}`.]: # 

[```bash ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:={UR_TYPE} initial_joint_controller:=forward_velocity_controller launch_rviz:=false ```]: # 

[Then use robot:=ur5 e.g.:]: # 

[```bash ros2 launch ohrc_teleoperation marker_teleoperation.launch.py robot:=ur5 ```]: # 


## Franka Research 3 & Franka Emika (Panda)


```bash
ros2 launch ohrc_hw_config fr3_sim_control.launch.py
```

or

```bash
ros2 launch ohrc_hw_config panda_sim_control.launch.py
```

Then use robot:=fr3_sim or robot:=panda_sim e.g.:

```bash
ros2 launch ohrc_teleoperation marker_teleoperation.launch.py robot:=fr3_sim
```

## Gen3 Lite

```bash
ros2 launch ohrc_hw_config gen3_lite_sim_control.launch.py
```

Then use robot:=gen3_lite_sim e.g.:

```bash
ros2 launch ohrc_teleoperation marker_teleoperation.launch.py robot:=gen3_lite_sim
```

## CRANE-X7

Run the following command to start the CRANE-X7 gazebo simulation, which has been installed automatically with OpenHRC if selected during setup:

```bash
ros2 launch ohrc_hw_config crane_x7_sim_control.launch.py
```

Then use robot:=crane_x7 e.g.:

```bash
ros2 launch ohrc_teleoperation marker_teleoperation.launch.py robot:=crane_x7
```


## myCobot 280 (M5)



```bash
ros2 launch ohrc_hw_config mycobot_sim_control.launch.py
```

Then use robot:=mycobot e.g.:

```bash
ros2 launch ohrc_teleoperation marker_teleoperation.launch.py robot:=mycobot
```


## xARM



```bash
ros2 launch ohrc_hw_config xarm6_sim_control.launch.py
```

Then use robot:=xarm6_sim e.g.:

```bash
ros2 launch ohrc_teleoperation marker_teleoperation.launch.py robot:=xarm6_sim
```
