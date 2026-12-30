"""mujoco_sim_node on the world of a flat floor (or a world file of your own).

  ros2 launch mujoco_ros2_sim_core mujoco_sim.launch.py [world:=<a world file>] [start_paused:=true] [gui:=true]

Then spawn robots through /spawn_entity (simulation_interfaces), as with the Unity simulator.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_world = os.path.join(get_package_share_directory('mujoco_ros2_sim_core'), 'worlds', 'flat.xml')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world, description='MuJoCo world file.'),
        DeclareLaunchArgument('start_paused', default_value='false',
                              description='true: wait for /set_simulation_state, as the Unity simulator does.'),
        DeclareLaunchArgument('realtime_factor', default_value='1.0'),
        DeclareLaunchArgument('gui', default_value='false',
                              description='true: a window on the simulation (the extension of mujoco_ros2_sim_gui, if it is installed).'),
        Node(
            package='mujoco_ros2_sim_core',
            executable='mujoco_sim_node',
            output='screen',
            parameters=[{
                'world': LaunchConfiguration('world'),
                'start_paused': ParameterValue(LaunchConfiguration('start_paused'), value_type=bool),
                'realtime_factor': ParameterValue(LaunchConfiguration('realtime_factor'), value_type=float),
                'gui': ParameterValue(LaunchConfiguration('gui'), value_type=bool),
            }],
        ),
    ])
