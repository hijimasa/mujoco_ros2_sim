// The GNSS receiver and the magnetic guide sensor of a robot's URDF: <sensor> of the types
// gnss, gnss_sky_view and magnetic_guide, in <simulation> (or <unity>), as the Unity
// simulator's SimulationControl.cs reads them.
#pragma once

#include <string>
#include <vector>

#include "mujoco_ros2_sim_sensors/gnss.hpp"
#include "mujoco_ros2_sim_sensors/magnetic_guide.hpp"

namespace mujoco_sim
{
namespace gnss_guide
{

struct Parsed
{
  std::vector<gnss::ReceiverSpec>         gnss_receivers;
  std::vector<gnss::SkyViewSpec>          gnss_sky_views;  // for the receiver on the same link
  std::vector<magnetic_guide::SensorSpec> magnetic_guides;
  std::vector<std::string>                warnings;
};

// The <sensor> types above.
const std::vector<std::string> &sensorTypes();

// Throws std::runtime_error with what is wrong.
Parsed parseUrdf(const std::string &urdf_xml);

}  // namespace gnss_guide
}  // namespace mujoco_sim
