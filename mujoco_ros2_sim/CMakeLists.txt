cmake_minimum_required(VERSION 3.16)
project(mujoco_ros2_sim NONE)

# A metapackage: `colcon build --packages-up-to mujoco_ros2_sim` builds the simulator and its
# extensions. The tests through the running node are mujoco_ros2_sim_tests.
find_package(ament_cmake REQUIRED)
ament_package()
