// See resources.hpp.
#include "mujoco_ros2_sim_core/resources.hpp"

#include "json.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <regex>
#include <set>
#include <sstream>

namespace mujoco_sim
{
namespace resources
{
namespace
{

using json::Json;
namespace fs = std::filesystem;

const size_t kMaxScannedFiles = 2000;

std::string readText(const std::string &path)
{
  std::ifstream in(path);
  if (!in)
  {
    throw std::runtime_error("cannot read " + path);
  }
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

std::string lowerExtension(const std::string &path)
{
  std::string ext = fs::path(path).extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return ext;
}

std::vector<std::string> strings(const Json *value)
{
  std::vector<std::string> out;
  if (value && value->type == Json::Array)
  {
    for (const Json &v : value->array)
    {
      if (v.type == Json::String)
      {
        out.push_back(v.string);
      }
    }
  }
  return out;
}

bool vec3(const Json *value, Vec3 &out)
{
  std::vector<double> n;
  if (!json::numbers(value, 3, n))
  {
    return false;
  }
  out = {n[0], n[1], n[2]};
  return true;
}

Bounds boundsOf(const Json *value, const std::string &pose, std::vector<std::string> &warnings)
{
  Bounds            bounds;
  const Json       *type_value = value ? value->get("type") : nullptr;
  std::string       type       = type_value && type_value->type == Json::String ? type_value->string : "";
  std::transform(type.begin(), type.end(), type.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (type.empty() || type == "empty")
  {
    return bounds;
  }
  if (type == "box")
  {
    Vec3 low, high;
    if (!vec3(value->get("min"), low) || !vec3(value->get("max"), high))
    {
      warnings.push_back("named pose '" + pose + "': box bounds without min and max, taken as none");
      return bounds;
    }
    bounds.type   = Bounds::kBox;
    bounds.points = {high, low};
    return bounds;
  }
  if (type == "sphere")
  {
    Vec3        centre{0.0, 0.0, 0.0};
    const Json *radius = value->get("radius");
    vec3(value->get("center"), centre);
    bounds.type   = Bounds::kSphere;
    bounds.points = {centre, {radius && radius->type == Json::Number ? radius->number : 0.0, 0.0, 0.0}};
    return bounds;
  }
  warnings.push_back("named pose '" + pose + "': bounds of type '" + type + "' are not known (box, sphere), taken as none");
  return bounds;
}

// ---- walking the search paths -------------------------------------------------------------

// A source as a path: "file:///dir" is "/dir".
std::string sourcePath(const std::string &source)
{
  return source.rfind("file://", 0) == 0 ? source.substr(7) : source;
}

// Every file under the roots, a root at a time, each directory's files by name; no file twice.
std::vector<std::string> walk(const std::vector<std::string> &configured, const char *configured_as,
                              const std::vector<std::string> &sources, const char *sources_as,
                              std::vector<std::string> &problems, bool &exhausted)
{
  std::vector<std::string> roots;
  const auto               add = [&](const std::string &source, const char *origin) {
    if (source.find_first_not_of(" \t\r\n") == std::string::npos)
    {
      return;
    }
    const std::string path = sourcePath(source);
    std::error_code   ignored;
    if (fs::exists(path, ignored))
    {
      roots.push_back(path);
    }
    else
    {
      problems.push_back(std::string("unrecognized ") + origin + " entry '" + source + "'");
    }
  };
  for (const auto &path : configured) { add(path, configured_as); }
  for (const auto &path : sources) { add(path, sources_as); }

  std::vector<std::string> files;
  std::set<std::string>    seen;
  size_t                   remaining = kMaxScannedFiles;
  exhausted                          = false;
  for (const auto &root : roots)
  {
    std::error_code ignored;
    if (fs::is_regular_file(root, ignored))
    {
      if (remaining == 0) { exhausted = true; break; }
      --remaining;
      if (seen.insert(root).second) { files.push_back(root); }
      continue;
    }
    std::vector<std::string> pending{root};
    while (!pending.empty() && !exhausted)
    {
      const std::string directory = pending.back();
      pending.pop_back();
      std::vector<std::string> here, below;
      std::error_code          error;
      for (fs::directory_iterator it(directory, error), end; !error && it != end; it.increment(error))
      {
        std::error_code kind;
        if (it->is_directory(kind)) { below.push_back(it->path().string()); }
        else if (it->is_regular_file(kind)) { here.push_back(it->path().string()); }
      }
      if (error)
      {
        problems.push_back("cannot read '" + directory + "': " + error.message());
        continue;
      }
      std::sort(here.begin(), here.end());
      std::sort(below.rbegin(), below.rend());  // the first by name is walked next
      pending.insert(pending.end(), below.begin(), below.end());
      for (const auto &file : here)
      {
        if (remaining == 0) { exhausted = true; break; }
        --remaining;
        if (seen.insert(file).second) { files.push_back(file); }
      }
    }
    if (exhausted) { break; }
  }
  return files;
}

std::string describeSpawnable(const std::string &path)
{
  const std::string ext  = lowerExtension(path);
  const std::string file = fs::path(path).filename().string();
  if (ext != ".urdf")
  {
    return ext.substr(1) + " mesh: " + file;
  }
  try
  {
    std::error_code ignored;
    if (fs::file_size(path, ignored) <= 4u * 1024u * 1024u)
    {
      const std::string text = readText(path);
      std::smatch       match;
      if (std::regex_search(text, match, std::regex("<robot[^>]*name\\s*=\\s*\"([^\"]*)\"")))
      {
        return "URDF robot '" + match[1].str() + "': " + file;
      }
    }
  }
  catch (const std::exception &)
  {
  }
  return "URDF: " + file;
}

// ---- a convex hull against a box (GJK) ----------------------------------------------------

Vec3   sub(const Vec3 &a, const Vec3 &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3   neg(const Vec3 &a) { return {-a[0], -a[1], -a[2]}; }
double dot(const Vec3 &a, const Vec3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec3   cross(const Vec3 &a, const Vec3 &b)
{
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

// The point of the hull less the point of the box that lie furthest along the direction: the
// two meet when these differences close in on the origin.
Vec3 support(const std::vector<Vec3> &hull, const Vec3 &low, const Vec3 &high, const Vec3 &direction)
{
  Vec3   best     = hull[0];
  double best_dot = dot(best, direction);
  for (size_t i = 1; i < hull.size(); ++i)
  {
    const double d = dot(hull[i], direction);
    if (d > best_dot)
    {
      best_dot = d;
      best     = hull[i];
    }
  }
  const Vec3 box{direction[0] <= 0.0 ? high[0] : low[0], direction[1] <= 0.0 ? high[1] : low[1],
                 direction[2] <= 0.0 ? high[2] : low[2]};
  return sub(best, box);
}

// Whether the simplex (its newest point first) holds the origin; if not, it is cut down to
// the part nearest the origin and the direction to look in next is given.
bool holdsOrigin(std::vector<Vec3> &simplex, Vec3 &direction)
{
  const Vec3 a = simplex[0], to_origin = neg(a);
  if (simplex.size() == 2)
  {
    const Vec3 ab = sub(simplex[1], a);
    if (dot(ab, to_origin) > 0.0)
    {
      direction = cross(cross(ab, to_origin), ab);
      return dot(direction, direction) < 1e-14;  // the origin is on the segment
    }
    simplex.erase(simplex.begin() + 1);
    direction = to_origin;
    return false;
  }
  if (simplex.size() == 3)
  {
    const Vec3 ab = sub(simplex[1], a), ac = sub(simplex[2], a), abc = cross(ab, ac);
    if (dot(cross(abc, ac), to_origin) > 0.0)
    {
      if (dot(ac, to_origin) > 0.0)
      {
        simplex.erase(simplex.begin() + 1);
        direction = cross(cross(ac, to_origin), ac);
        return false;
      }
      simplex.erase(simplex.begin() + 2);
      return holdsOrigin(simplex, direction);
    }
    if (dot(cross(ab, abc), to_origin) > 0.0)
    {
      simplex.erase(simplex.begin() + 2);
      return holdsOrigin(simplex, direction);
    }
    const double side = dot(abc, to_origin);
    if (side > 0.0)
    {
      direction = abc;
    }
    else if (side < 0.0)
    {
      std::swap(simplex[1], simplex[2]);
      direction = neg(abc);
    }
    else
    {
      return true;  // in the triangle's plane and within it
    }
    return false;
  }
  const Vec3 ab = sub(simplex[1], a), ac = sub(simplex[2], a), ad = sub(simplex[3], a);
  if (dot(cross(ab, ac), to_origin) > 0.0)
  {
    simplex.erase(simplex.begin() + 3);
    return holdsOrigin(simplex, direction);
  }
  if (dot(cross(ac, ad), to_origin) > 0.0)
  {
    simplex.erase(simplex.begin() + 1);
    return holdsOrigin(simplex, direction);
  }
  if (dot(cross(ad, ab), to_origin) > 0.0)
  {
    simplex.erase(simplex.begin() + 2);
    return holdsOrigin(simplex, direction);
  }
  return true;
}

bool hullMeetsBox(const std::vector<Vec3> &hull, const Vec3 &low, const Vec3 &high)
{
  const Vec3 seed{(low[0] + high[0]) / 2 - hull[0][0], (low[1] + high[1]) / 2 - hull[0][1], (low[2] + high[2]) / 2 - hull[0][2]};
  Vec3       direction = dot(seed, seed) > 1e-12 ? seed : Vec3{1.0, 0.0, 0.0};
  std::vector<Vec3> simplex{support(hull, low, high, direction)};
  direction = neg(simplex[0]);
  for (int i = 0; i < 32; ++i)
  {
    if (dot(direction, direction) < 1e-14)
    {
      return true;
    }
    const Vec3 next = support(hull, low, high, direction);
    if (dot(next, direction) < 0.0)
    {
      return false;
    }
    simplex.insert(simplex.begin(), next);
    if (holdsOrigin(simplex, direction))
    {
      return true;
    }
  }
  return true;  // not settled: taken as meeting, as the Unity simulator does
}

}  // namespace

Config parseConfig(const std::string &text)
{
  const Json root = json::JsonReader(text).read();
  if (root.type != Json::Object)
  {
    throw std::runtime_error("not a JSON object");
  }
  Config config;
  config.spawnable_paths = strings(root.get("spawnable_paths"));
  config.world_paths     = strings(root.get("world_paths"));
  const Json *poses      = root.get("named_poses");
  if (poses && poses->type == Json::Array)
  {
    std::set<std::string> names;
    for (const Json &entry : poses->array)
    {
      const Json       *name_value = entry.get("name");
      const std::string name       = name_value && name_value->type == Json::String ? name_value->string : "";
      if (name.empty())
      {
        config.warnings.push_back("a named pose without a name was left out");
        continue;
      }
      if (!names.insert(name).second)
      {
        config.warnings.push_back("named pose '" + name + "' is there twice; the later one was left out");
        continue;
      }
      NamedPose pose;
      pose.name = name;
      if (const Json *description = entry.get("description"))
      {
        pose.description = description->type == Json::String ? description->string : "";
      }
      pose.tags = strings(entry.get("tags"));
      vec3(entry.get("position"), pose.position);
      std::vector<double> q;
      Vec3                rpy;
      if (json::numbers(entry.get("orientation"), 4, q))
      {
        pose.orientation = {q[0], q[1], q[2], q[3]};
      }
      else if (vec3(entry.get("rpy"), rpy))
      {
        const double cr = std::cos(rpy[0] / 2), sr = std::sin(rpy[0] / 2);
        const double cp = std::cos(rpy[1] / 2), sp = std::sin(rpy[1] / 2);
        const double cy = std::cos(rpy[2] / 2), sy = std::sin(rpy[2] / 2);
        pose.orientation = {sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
                            cr * cp * cy + sr * sp * sy};
      }
      pose.bounds = boundsOf(entry.get("bounds"), name, config.warnings);
      config.named_poses.push_back(pose);
    }
  }
  return config;
}

Config loadConfig(const std::string &path)
{
  Config      config;
  std::string from = path;
  if (from.empty())
  {
    const char *env = std::getenv("SIMULATION_RESOURCES_CONFIG");
    from            = env ? env : "";
  }
  if (from.empty())
  {
    return config;
  }
  try
  {
    config      = parseConfig(readText(from));
    config.path = from;
  }
  catch (const std::exception &e)
  {
    config       = Config();
    config.error = "simulation resources " + from + ": " + e.what();
  }
  return config;
}

bool knownTagMode(const std::vector<std::string> &wanted, int mode) { return wanted.empty() || mode == 0 || mode == 1; }

bool matchesTags(const std::vector<std::string> &have, const std::vector<std::string> &wanted, int mode)
{
  if (wanted.empty())
  {
    return true;
  }
  const auto has = [&have](const std::string &tag) { return std::find(have.begin(), have.end(), tag) != have.end(); };
  return mode == 1 ? std::all_of(wanted.begin(), wanted.end(), has) : std::any_of(wanted.begin(), wanted.end(), has);
}

size_t pointsNeeded(int bounds_type)
{
  return bounds_type == Bounds::kConvexHull ? 3 : (bounds_type == Bounds::kBox || bounds_type == Bounds::kSphere) ? 2 : 0;
}

bool overlaps(const Bounds &bounds, const Vec3 &low, const Vec3 &high)
{
  if (bounds.type == Bounds::kBox)
  {
    for (size_t k = 0; k < 3; ++k)
    {
      const double filter_low  = std::min(bounds.points[0][k], bounds.points[1][k]);
      const double filter_high = std::max(bounds.points[0][k], bounds.points[1][k]);
      if (low[k] > filter_high || high[k] < filter_low)
      {
        return false;
      }
    }
    return true;
  }
  if (bounds.type == Bounds::kConvexHull)
  {
    return hullMeetsBox(bounds.points, low, high);
  }
  // A sphere: its centre, and its radius in the second point's x.
  const Vec3  &centre = bounds.points[0];
  const double radius = bounds.points[1][0];
  double       square = 0.0;
  for (size_t k = 0; k < 3; ++k)
  {
    const double nearest = std::min(std::max(centre[k], low[k]), high[k]);
    square += (nearest - centre[k]) * (nearest - centre[k]);
  }
  return square <= radius * radius;
}

std::vector<Spawnable> findSpawnables(const std::vector<std::string> &configured, const std::vector<std::string> &sources,
                                      std::vector<std::string> &problems)
{
  static const std::set<std::string> extensions = {".urdf", ".obj", ".stl"};  // what /spawn_entity reads
  bool                               exhausted  = false;
  std::vector<Spawnable>             found;
  for (const auto &file : walk(configured, "spawnable_paths", sources, "sources", problems, exhausted))
  {
    if (extensions.count(lowerExtension(file)))
    {
      found.push_back({file, describeSpawnable(file)});
    }
  }
  if (exhausted)
  {
    problems.push_back("stopped after scanning " + std::to_string(kMaxScannedFiles) + " files; narrow spawnable_paths");
  }
  return found;
}

World describeWorld(const scene::Scene &scene, const std::string &fallback_name)
{
  World world;
  world.name        = !scene.name.empty() ? scene.name : fallback_name;
  world.description = !scene.description.empty() ? scene.description
                                                 : "Scene JSON with " + std::to_string(scene.objects.size()) + " object(s)";
  world.tags        = scene.tags;
  return world;
}

std::vector<World> findWorlds(const std::vector<std::string> &configured, const std::vector<std::string> &sources,
                              std::vector<std::string> &problems)
{
  bool               exhausted = false;
  std::vector<World> found;
  for (const auto &file : walk(configured, "world_paths", sources, "additional_sources", problems, exhausted))
  {
    const std::string ext  = lowerExtension(file);
    const bool        json = ext == ".json", sdf = ext == ".sdf" || ext == ".world";
    if (!json && !sdf)
    {
      continue;
    }
    scene::Scene parsed;
    std::string  error;
    try
    {
      const std::string text = readText(file);
      const std::string dir  = fs::path(file).parent_path().string();
      // Other JSON (configuration files) and other XML lie in the same directories: what
      // is not a world is passed over without a word.
      if (!(json ? scene::parseSceneJson(text, parsed, error)
                 : scene::parseSdfWorld(text, dir, scene::modelSearchRoots(dir), parsed, error)))
      {
        continue;
      }
    }
    catch (const std::exception &e)
    {
      problems.push_back("cannot read '" + file + "': " + e.what());
      continue;
    }
    World world = describeWorld(parsed, fs::path(file).stem().string());
    world.path  = file;
    found.push_back(world);
  }
  if (exhausted)
  {
    problems.push_back("stopped after scanning " + std::to_string(kMaxScannedFiles) + " files; narrow world_paths");
  }
  return found;
}

std::string fileUri(const std::string &path)
{
  std::error_code ignored;
  const fs::path  absolute = fs::absolute(path, ignored);
  return "file://" + (ignored ? path : absolute.lexically_normal().string());
}

}  // namespace resources
}  // namespace mujoco_sim
