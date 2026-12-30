# mujoco_ros2_sim
English | [日本語](README-ja.md)

![Robots driven through ros2_control with a LiDAR and a camera, shapes only the sensors see, a magnetic guide sensor, a GNSS receiver among buildings, a servo model](doc/overview.gif)

A [MuJoCo](https://github.com/google-deepmind/mujoco) simulator for ROS 2 (Humble). One node,
`mujoco_sim_node`, puts robots given as URDF into a MuJoCo world through the
[simulation_interfaces](https://github.com/ros-simulation/simulation_interfaces) services and
speaks ROS topics: joint commands and joint states, ground truth, `/clock` and sensors.

The topics, the services and the URDF extensions (`<simulation>`, `<collision_material>`,
`<servo_model>`) are those of
[Unity_ROS2_Robot_Simulator](https://github.com/REACT-ROBOT/Unity_ROS2_Robot_Simulator), so a
robot description, a launch file or a test written for that simulator runs against this one
mostly unchanged.

A workspace to try it in, with a robot to drive, is
[MuJoCo_ROS2_sample](https://github.com/hijimasa/MuJoCo_ROS2_sample); the scenes above are its demos.

## Packages

| Package | What it holds |
|---|---|
| [mujoco_ros2_sim](mujoco_ros2_sim/) | Metapackage: `colcon build --packages-up-to mujoco_ros2_sim` builds the node and its extensions |
| [mujoco_ros2_sim_core](mujoco_ros2_sim_core/) | The node: MuJoCo, URDF to MJCF, meshes (convex decomposition), worlds, the simulation services, joints and ground truth, thrusters and a body-velocity drive, the extension mechanism. **Its README is the reference** |
| [mujoco_ros2_sim_sensors](mujoco_ros2_sim_sensors/) | Extension `sensors`: LiDAR, IMU, contact sensor, cameras (colour, depth, RGB-D, fisheye, panoramic), a GNSS receiver with multipath, a magnetic guide sensor |
| [mujoco_ros2_sim_gui](mujoco_ros2_sim_gui/) | Extension `gui`: a window on the simulation, opened only when asked for |
| [mujoco_ros2_sim_tests](mujoco_ros2_sim_tests/) | Tests through the running node (`colcon test`) |

The READMEs of the packages are in Japanese.

## Build and run

In a ROS 2 Humble workspace whose `src` holds this repository,
[simulation_interfaces](https://github.com/ros-simulation/simulation_interfaces) (2.1.0) and
[simulation_ros2_utils](https://github.com/REACT-ROBOT/simulation_ros2_utils):

```bash
sudo apt install libegl-dev libjpeg-dev ros-humble-gps-msgs ros-humble-nmea-msgs   # cameras, GNSS topics (optional)
colcon build --packages-up-to mujoco_ros2_sim        # do not use --symlink-install
source install/setup.bash
ros2 launch mujoco_ros2_sim_core mujoco_sim.launch.py          # gui:=true for the window
```

The first build downloads the MuJoCo 4.2.0 release, the V-HACD 4.1.0 header and the GLFW 3.4
sources. Robots are then spawned with `/spawn_entity`.

Extensions are loaded by pluginlib (base class `mujoco_sim::Extension` of
`mujoco_ros2_sim_core`). After a change to a header of `mujoco_ros2_sim_core`, rebuild the
extension packages too.

## License

Apache License 2.0 ([LICENSE](LICENSE)). What is ported from other projects and what is
downloaded at build time is listed in [NOTICE](NOTICE).
