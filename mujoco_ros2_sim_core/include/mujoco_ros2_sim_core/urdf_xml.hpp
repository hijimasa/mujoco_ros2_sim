// Reading a URDF's elements: what the converter and the extensions share.
#pragma once

#include <tinyxml2.h>

#include <array>
#include <cctype>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>

#include "mujoco_ros2_sim_core/urdf_to_mjcf.hpp"

namespace mujoco_sim
{
namespace urdf
{

// "x y z"; the fallback where there is no text. Throws std::runtime_error on other text.
inline std::array<double, 3> vec3(const char *text, const std::array<double, 3> &fallback = {0.0, 0.0, 0.0})
{
  if (!text)
  {
    return fallback;
  }
  std::istringstream    in(text);
  std::array<double, 3> v{};
  if (!(in >> v[0] >> v[1] >> v[2]))
  {
    throw std::runtime_error(std::string("not three numbers: '") + text + "'");
  }
  return v;
}

// The number in a child element's text; the fallback without the child.
inline double childValue(const tinyxml2::XMLElement *parent, const char *child, double fallback)
{
  const tinyxml2::XMLElement *e = parent ? parent->FirstChildElement(child) : nullptr;
  return (e && e->GetText()) ? std::stod(e->GetText()) : fallback;
}

// "true", "1", "false", "0" (in any case, with blanks around); the fallback for anything else.
inline bool flagOf(const char *value, bool fallback)
{
  if (!value)
  {
    return fallback;
  }
  std::string text = value;
  for (char &c : text)
  {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  const size_t first = text.find_first_not_of(" \t\n");
  const size_t last  = text.find_last_not_of(" \t\n");
  text               = first == std::string::npos ? "" : text.substr(first, last - first + 1);
  return text == "true" || text == "1" ? true : (text == "false" || text == "0" ? false : fallback);
}

// The flag in a child element's text; the fallback without the child.
inline bool childFlag(const tinyxml2::XMLElement *parent, const char *child, bool fallback)
{
  const tinyxml2::XMLElement *e = parent ? parent->FirstChildElement(child) : nullptr;
  return e ? flagOf(e->GetText(), fallback) : fallback;
}

// URDF rpy: rotations about the fixed axes x, y, z in that order. The quaternion is w x y z.
inline std::array<double, 4> quatFromRpy(const std::array<double, 3> &rpy)
{
  const double cr = std::cos(rpy[0] / 2), sr = std::sin(rpy[0] / 2);
  const double cp = std::cos(rpy[1] / 2), sp = std::sin(rpy[1] / 2);
  const double cy = std::cos(rpy[2] / 2), sy = std::sin(rpy[2] / 2);
  return {cy * cp * cr + sy * sp * sr, cy * cp * sr - sy * sp * cr, cy * sp * cr + sy * cp * sr,
          sy * cp * cr - cy * sp * sr};
}

// The <origin> under an element; no turn and no shift without one.
inline Pose originOf(const tinyxml2::XMLElement *parent)
{
  Pose                        pose;
  const tinyxml2::XMLElement *origin = parent ? parent->FirstChildElement("origin") : nullptr;
  if (origin)
  {
    pose.xyz  = vec3(origin->Attribute("xyz"));
    pose.quat = quatFromRpy(vec3(origin->Attribute("rpy")));
  }
  return pose;
}

}  // namespace urdf
}  // namespace mujoco_sim
