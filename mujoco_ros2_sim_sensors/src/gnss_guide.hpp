// The GNSS receiver and the magnetic guide sensor (gnss_guide.cpp), as the part of the
// extension "sensors" that they are.
#pragma once

#include <memory>

#include <mujoco_ros2_sim_core/extension.hpp>

namespace mujoco_ros2_sim_sensors
{

std::unique_ptr<mujoco_sim::Extension> makeGnssGuide();

}  // namespace mujoco_ros2_sim_sensors
