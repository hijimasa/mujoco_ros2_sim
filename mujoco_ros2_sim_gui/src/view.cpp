#include "mujoco_ros2_sim_gui/view.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>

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
  return {"Space\nRight\nCtrl+R\nLeft drag\nRight drag\nWheel\nClick\nDouble click\nCtrl + drag\nShift + drag\nDelete, Ctrl+D\nTab\n[ ]\nEsc\nF\nC\nG\nP\nE\n"
          "Drop a file\nH",
          "play / pause\none step (paused)\nreset the state and the time\nturn the view\nmove the view (Shift: up and down)\n"
          "nearer / farther\nchoose what is there\nfollow that robot\npull at a body (left: turn it, right: push it)\n"
          "move a placed object (left: along the ground, right: turn it)\ndelete / copy the one chosen\n"
          "follow the next robot\nthe view of a robot's camera: the one before / the next\nstop following, the window's own view\nsee everything\n"
          "collision shapes / what is seen\ngrid\nsave a picture\npanel: spawn, objects, entities, joints, sensors, view, settings\n"
          "spawn it (URDF, mesh) or load it (world)\nthis help"};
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

std::string placedKindName(PlacedKind kind)
{
  switch (kind)
  {
    case PlacedKind::Cube: return "Cube";
    case PlacedKind::Sphere: return "Sphere";
    case PlacedKind::Cylinder: return "Cylinder";
    case PlacedKind::DirectionalLight: return "DirectionalLight";
    case PlacedKind::PointLight: return "PointLight";
    case PlacedKind::SpotLight: return "SpotLight";
    default: return "Mesh";
  }
}

std::string sceneTypeName(PlacedKind kind)
{
  return kind == PlacedKind::DirectionalLight ? "Directional Light"
         : kind == PlacedKind::PointLight     ? "Point Light"
         : kind == PlacedKind::SpotLight      ? "Spot Light"
                                              : placedKindName(kind);
}

bool isLight(PlacedKind kind)
{
  return kind == PlacedKind::DirectionalLight || kind == PlacedKind::PointLight || kind == PlacedKind::SpotLight;
}

PlacedObject tidied(PlacedObject object)
{
  for (double &s : object.size)
  {
    s = std::max(1e-3, std::fabs(s));
  }
  for (double &c : object.rgb)
  {
    c = std::clamp(c, 0.0, 1.0);
  }
  if (isLight(object.kind) || object.kind == PlacedKind::Mesh)
  {
    object.size = {1.0, 1.0, 1.0};
  }
  if (object.kind == PlacedKind::Sphere)
  {
    object.size[1] = object.size[2] = object.size[0];
  }
  if (object.kind == PlacedKind::Cylinder)
  {
    object.size[1] = object.size[0];
  }
  return object;
}

std::string placedUrdf(const std::string &name, const PlacedObject &given)
{
  const PlacedObject object = tidied(given);
  char               shape[160];
  if (object.kind == PlacedKind::Mesh)
  {
    return "";
  }
  if (isLight(object.kind))
  {
    std::snprintf(shape, sizeof shape, "<light type=\"%s\" rgb=\"%.4g %.4g %.4g\"/>",
                  object.kind == PlacedKind::DirectionalLight ? "directional" : object.kind == PlacedKind::PointLight ? "point" : "spot",
                  object.rgb[0], object.rgb[1], object.rgb[2]);
    return "<?xml version=\"1.0\"?>\n<robot name=\"" + name + "\">\n"
           "  <link name=\"world\"/>\n"
           "  <link name=\"body\">\n    " + shape + "\n  </link>\n"
           "  <joint name=\"fixed\" type=\"fixed\"><parent link=\"world\"/><child link=\"body\"/></joint>\n"
           "</robot>\n";
  }
  char colour[96];
  std::snprintf(colour, sizeof colour, "%.4g %.4g %.4g 1", object.rgb[0], object.rgb[1], object.rgb[2]);
  if (object.kind == PlacedKind::Cube)
  {
    std::snprintf(shape, sizeof shape, "<box size=\"%.6g %.6g %.6g\"/>", object.size[0], object.size[1], object.size[2]);
  }
  else if (object.kind == PlacedKind::Sphere)
  {
    std::snprintf(shape, sizeof shape, "<sphere radius=\"%.6g\"/>", 0.5 * object.size[0]);
  }
  else
  {
    std::snprintf(shape, sizeof shape, "<cylinder radius=\"%.6g\" length=\"%.6g\"/>", 0.5 * object.size[0], 2.0 * object.size[2]);
  }
  const std::string geometry = std::string("<geometry>") + shape + "</geometry>";
  return "<?xml version=\"1.0\"?>\n<robot name=\"" + name + "\">\n"
         "  <link name=\"world\"/>\n"
         "  <link name=\"body\">\n"
         "    <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n"
         "    <visual>" + geometry + "<material name=\"placed\"><color rgba=\"" + colour + "\"/></material></visual>\n"
         "    <collision>" + geometry + "</collision>\n"
         "  </link>\n"
         "  <joint name=\"fixed\" type=\"fixed\"><parent link=\"world\"/><child link=\"body\"/></joint>\n"
         "</robot>\n";
}

namespace
{
const double kRadians = 3.14159265358979323846 / 180.0;
}

std::array<double, 4> quatOfRpy(const std::array<double, 3> &rpy_deg)
{
  const double cr = std::cos(0.5 * rpy_deg[0] * kRadians), sr = std::sin(0.5 * rpy_deg[0] * kRadians);
  const double cp = std::cos(0.5 * rpy_deg[1] * kRadians), sp = std::sin(0.5 * rpy_deg[1] * kRadians);
  const double cy = std::cos(0.5 * rpy_deg[2] * kRadians), sy = std::sin(0.5 * rpy_deg[2] * kRadians);
  return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
}

std::array<double, 3> rpyOfQuat(const std::array<double, 4> &q)
{
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  const double roll  = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  const double pitch = std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
  const double yaw   = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  return {roll / kRadians, pitch / kRadians, yaw / kRadians};
}

bool threeNumbers(const std::string &text, std::array<double, 3> &numbers)
{
  std::vector<double> found;
  const char         *at = text.c_str();
  while (*at)
  {
    if (*at == ' ' || *at == ',' || *at == '\t')
    {
      ++at;
      continue;
    }
    char        *end   = nullptr;
    const double value = std::strtod(at, &end);
    if (end == at || !std::isfinite(value))
    {
      return false;
    }
    found.push_back(value);
    at = end;
  }
  if (found.size() == 1)
  {
    found.assign(3, found[0]);
  }
  if (found.size() != 3)
  {
    return false;
  }
  std::copy(found.begin(), found.end(), numbers.begin());
  return true;
}

std::string threeText(const std::array<double, 3> &numbers)
{
  char text[96];
  std::snprintf(text, sizeof text, "%.2f %.2f %.2f", numbers[0], numbers[1], numbers[2]);
  return text;
}

std::string sceneJson(const std::vector<PlacedObject> &objects)
{
  std::string json = "{\n  \"objects\": [";
  for (size_t i = 0; i < objects.size(); ++i)
  {
    const PlacedObject object = tidied(objects[i]);
    // The turn as Unity writes it: its quaternion (x, y, z, w) is ours (y, -z, -x, w), and its
    // three angles are about z, then x, then y.
    const std::array<double, 4> q = quatOfRpy(object.rpy_deg);
    const double w = q[0], x = q[2], y = -q[3], z = -q[1];
    const double about_x = std::asin(std::clamp(-2.0 * (y * z - w * x), -1.0, 1.0));
    const double about_y = std::atan2(2.0 * (x * z + w * y), 1.0 - 2.0 * (x * x + y * y));
    const double about_z = std::atan2(2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z));
    std::string mesh_path;  // as a JSON string
    for (char c : object.mesh_path)
    {
      if (c == '"' || c == '\\')
      {
        mesh_path.push_back('\\');
      }
      mesh_path.push_back(c);
    }
    char text[512];
    // A place (x, y, z) of ours is Unity's (-y, z, x); a scale along our (x, y, z) is Unity's (y, z, x).
    std::snprintf(text, sizeof text,
                  "%s\n    {\n      \"type\": \"%s\",\n      \"position\": [%.6g, %.6g, %.6g],\n"
                  "      \"rotationEuler\": [%.6g, %.6g, %.6g],\n      \"scale\": [%.6g, %.6g, %.6g],\n"
                  "      \"color\": [%.4g, %.4g, %.4g, 1],\n      \"meshPath\": \"",
                  i ? "," : "", sceneTypeName(object.kind).c_str(), 0.0 - object.xyz[1], object.xyz[2], object.xyz[0],
                  about_x / kRadians + 0.0, about_y / kRadians + 0.0, about_z / kRadians + 0.0,  // + 0.0: no "-0"
                  object.size[1], object.size[2], object.size[0], object.rgb[0], object.rgb[1], object.rgb[2]);
    json += text + mesh_path + "\",\n      \"isActive\": true\n    }";
  }
  json += objects.empty() ? "]\n}\n" : "\n  ]\n}\n";
  return json;
}

std::array<int, 2> previewSize(int width, int height, int most_width, int most_height)
{
  if (width <= 0 || height <= 0 || most_width <= 0 || most_height <= 0)
  {
    return {0, 0};
  }
  const double scale = std::min({1.0, static_cast<double>(most_width) / width, static_cast<double>(most_height) / height});
  return {std::max(1, static_cast<int>(width * scale)), std::max(1, static_cast<int>(height * scale))};
}

std::vector<std::string> meshFilesOf(const std::string &path)
{
  const auto is_mesh = [](const std::filesystem::path &file) {
    std::string ext = file.extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext == ".stl" || ext == ".obj";
  };
  std::vector<std::string> files;
  std::error_code          failed;
  if (std::filesystem::is_directory(path, failed))
  {
    for (std::filesystem::directory_iterator it(path, failed), end; !failed && it != end; it.increment(failed))
    {
      if (it->is_regular_file(failed) && is_mesh(it->path()))
      {
        files.push_back(it->path().string());
      }
    }
    std::sort(files.begin(), files.end());
  }
  else if (std::filesystem::is_regular_file(path, failed) && is_mesh(path))
  {
    files.push_back(path);
  }
  return files;
}

std::vector<unsigned char> resized(const std::vector<unsigned char> &rgb, int width, int height, int to_width, int to_height)
{
  std::vector<unsigned char> out;
  if (width <= 0 || height <= 0 || to_width <= 0 || to_height <= 0 || rgb.size() < static_cast<size_t>(3) * width * height)
  {
    return out;
  }
  out.resize(static_cast<size_t>(3) * to_width * to_height);
  for (int row = 0; row < to_height; ++row)
  {
    // The first row drawn is the bottom one: the last of the picture.
    const int from_row = height - 1 - std::min(height - 1, (2 * row + 1) * height / (2 * to_height));
    for (int col = 0; col < to_width; ++col)
    {
      const int            from_col = std::min(width - 1, (2 * col + 1) * width / (2 * to_width));
      const unsigned char *from     = rgb.data() + 3 * (static_cast<size_t>(from_row) * width + from_col);
      std::copy(from, from + 3, out.begin() + 3 * (static_cast<size_t>(row) * to_width + col));
    }
  }
  return out;
}

}  // namespace mujoco_ros2_sim_gui
