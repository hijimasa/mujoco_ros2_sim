#include "mujoco_ros2_sim_gui/view.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <ctime>

namespace mujoco_ros2_sim_gui
{

void Pace::frame(double wall, double sim)
{
  if (!frames_.empty() && sim < frames_.back().second)
  {
    frames_.clear();  // the time went back (a reset): what was counted is of no use
  }
  frames_.emplace_back(wall, sim);
  while (frames_.size() > 2 && wall - frames_.front().first > 1.0)
  {
    frames_.pop_front();
  }
  const double span = frames_.back().first - frames_.front().first;
  factor_           = span > 0.1 ? std::max(0.0, (frames_.back().second - frames_.front().second) / span) : 0.0;
}

std::string statusLine(const std::string &state, double sim_time, double factor, const std::string &followed,
                       bool collision_shapes)
{
  char text[256];
  if (state == "playing")
  {
    std::snprintf(text, sizeof text, "playing   %.2f s   x%.2f", sim_time, factor);
  }
  else
  {
    std::snprintf(text, sizeof text, "%s   %.2f s", state.c_str(), sim_time);
  }
  std::string line = text;
  if (!followed.empty())
  {
    line += "   " + followed;
  }
  if (collision_shapes)
  {
    line += "   collision shapes";
  }
  return line;
}

std::pair<std::string, std::string> helpText()
{
  return {"Space\nRight\nCtrl+R\nLeft drag\nRight drag\nWheel\nDouble click\nTab\nEsc\nF\nC\nG\nP\nE\nDrop a file\nH",
          "play / pause\none step (paused)\nreset the state and the time\nturn the view\nmove the view (Shift: up and down)\n"
          "nearer / farther\nfollow that robot\nfollow the next robot\nstop following\nsee everything\n"
          "collision shapes / what is seen\ngrid\nsave a picture\npanel: spawn, entities, joints, sensors\nspawn it (URDF, mesh) or load it (world)\nthis help"};
}

Look lookAtAll(const std::vector<std::array<double, 3>> &points, double fovy_deg)
{
  Look look;
  if (points.empty())
  {
    return look;
  }
  std::array<double, 3> low = points.front(), high = points.front();
  for (const auto &p : points)
  {
    for (int i = 0; i < 3; ++i)
    {
      low[i]  = std::min(low[i], p[i]);
      high[i] = std::max(high[i], p[i]);
    }
  }
  double radius = 0.0;
  for (int i = 0; i < 3; ++i)
  {
    look.at[i] = 0.5 * (low[i] + high[i]);
  }
  for (const auto &p : points)
  {
    radius = std::max(radius, std::hypot(p[0] - look.at[0], p[1] - look.at[1], p[2] - look.at[2]));
  }
  radius += 1.0;  // a robot is not a point, and wants room around it
  const double half = 0.5 * std::clamp(fovy_deg, 10.0, 120.0) * 3.14159265358979323846 / 180.0;
  look.distance     = radius / std::sin(half);
  return look;
}

LookFrom lookFrom(const std::array<double, 3> &eye, const std::array<double, 3> &at)
{
  LookFrom look;
  look.at = at;
  const double dx = at[0] - eye[0], dy = at[1] - eye[1], dz = at[2] - eye[2];
  const double distance = std::hypot(dx, dy, dz);
  if (distance < 1e-9)
  {
    return look;
  }
  const double degrees = 180.0 / 3.14159265358979323846;
  look.distance  = distance;
  look.elevation = std::asin(std::clamp(dz / distance, -1.0, 1.0)) * degrees;
  look.azimuth   = std::hypot(dx, dy) < 1e-9 ? 0.0 : std::atan2(dy, dx) * degrees;
  return look;
}

std::string pictureName(long long seconds_since_epoch, int number, const std::string &extension)
{
  const std::time_t t = static_cast<std::time_t>(seconds_since_epoch);
  std::tm           local{};
  localtime_r(&t, &local);
  char text[96];
  std::snprintf(text, sizeof text, "mujoco_sim_%04d%02d%02d_%02d%02d%02d_%d.%s", local.tm_year + 1900, local.tm_mon + 1,
                local.tm_mday, local.tm_hour, local.tm_min, local.tm_sec, number, extension.c_str());
  return text;
}

FileKind fileKind(const std::string &path)
{
  const size_t dot = path.rfind('.'), slash = path.rfind('/');
  if (dot == std::string::npos || (slash != std::string::npos && dot < slash))
  {
    return FileKind::Other;
  }
  std::string extension = path.substr(dot + 1);
  std::transform(extension.begin(), extension.end(), extension.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (extension == "urdf" || extension == "stl" || extension == "obj")
  {
    return FileKind::Entity;
  }
  if (extension == "json" || extension == "sdf" || extension == "world")
  {
    return FileKind::World;
  }
  return FileKind::Other;
}

std::string entityName(const std::string &path, const std::vector<std::string> &taken)
{
  const size_t slash = path.rfind('/');
  std::string  stem  = slash == std::string::npos ? path : path.substr(slash + 1);
  const size_t dot   = stem.rfind('.');
  if (dot != std::string::npos && dot > 0)
  {
    stem.erase(dot);
  }
  // What ROS takes in a topic: letters, digits and single underscores, none at either end.
  std::string plain;
  for (char c : stem)
  {
    const bool keep = std::isalnum(static_cast<unsigned char>(c)) != 0;
    if (keep || (!plain.empty() && plain.back() != '_'))
    {
      plain.push_back(keep ? c : '_');
    }
  }
  while (!plain.empty() && plain.back() == '_')
  {
    plain.pop_back();
  }
  stem = plain;
  if (stem.empty() || std::isdigit(static_cast<unsigned char>(stem.front())))
  {
    stem = "entity" + (stem.empty() ? std::string() : "_" + stem);
  }
  std::string name = stem;
  for (int n = 1; std::find(taken.begin(), taken.end(), name) != taken.end(); ++n)
  {
    name = stem + "_" + std::to_string(n);
  }
  return name;
}

std::array<double, 2> freeSpot(const std::vector<std::array<double, 2>> &occupied)
{
  for (int i = 0; i < 32; ++i)
  {
    const bool free = std::none_of(occupied.begin(), occupied.end(),
                                   [i](const std::array<double, 2> &p) { return std::hypot(p[0] - i, p[1]) < 1.0; });
    if (free)
    {
      return {static_cast<double>(i), 0.0};
    }
  }
  return {0.0, 0.0};
}

SliderRange sliderRange(bool sliding, bool limited, double low, double high, double now)
{
  if (limited && high > low)
  {
    return {low, high};
  }
  return sliding ? SliderRange{now - 0.5, now + 0.5} : SliderRange{-180.0, 180.0};
}

std::string endOf(const std::string &text, size_t most)
{
  if (text.size() <= most)
  {
    return text;
  }
  return most <= 3 ? text.substr(text.size() - most) : "..." + text.substr(text.size() - (most - 3));
}

}  // namespace mujoco_ros2_sim_gui
