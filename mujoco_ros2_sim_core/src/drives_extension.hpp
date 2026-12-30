// The thrusters and the drive by a body velocity (drives_extension.cpp): the extension the
// node always has.
#pragma once

#include <memory>

#include "mujoco_ros2_sim_core/extension.hpp"

namespace mujoco_sim
{

std::shared_ptr<Extension> makeDrivesExtension();

}  // namespace mujoco_sim
