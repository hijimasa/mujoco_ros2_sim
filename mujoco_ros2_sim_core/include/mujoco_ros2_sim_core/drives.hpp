// What drives a robot from outside in the Unity simulator, besides its joints: a thruster on a
// link and the drive of the whole robot by a body velocity.
#pragma once

#include <array>
#include <string>

namespace mujoco_sim
{

// <sensor type="thruster">: a force on a link, at a place and in a direction fixed to it,
// of a throttle (std_msgs/Float32, -1 to 1) times max_force. The Unity simulator's
// LinkThruster, with its defaults.
struct ThrusterSpec
{
  std::string           link;
  std::string           id;                         // the sensor's "id" attribute, to tell several on a link apart
  std::array<double, 3> position{0.0, 0.0, 0.0};    // [m] <origin xyz>, in the link's frame
  std::array<double, 3> direction{1.0, 0.0, 0.0};   // <axis xyz> turned by <origin rpy>, in the link's frame, of length 1
  double                max_force{100.0};           // [N]
  double                initial_throttle{0.0};
  std::string           command_topic;              // none: the initial throttle stays
};

// <sensor type="body_twist_drive">: the whole robot driven by a body velocity
// (geometry_msgs/Twist: x ahead, y to the left, turning about z) with a force and a torque
// on it, in the place of wheels. The Unity simulator's BodyTwistDrive, with its defaults.
struct TwistDriveSpec
{
  std::string command_topic;  // empty: /<robot>/cmd_vel
  double      max_linear_velocity{3.6};       // [m/s]
  double      max_angular_velocity{6.0};      // [rad/s]
  double      max_linear_acceleration{4.0};   // [m/s^2]
  double      max_angular_acceleration{8.0};  // [rad/s^2]
  double      command_timeout{0.5};           // [s] of simulated time without a command before it stops; <= 0: never
};

}  // namespace mujoco_sim
