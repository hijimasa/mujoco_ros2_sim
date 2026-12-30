// What the simulator can be asked about besides the entities in it: the files it could spawn,
// the worlds it could load and the named poses, all from simulation_resources.json (as in the
// Unity simulator: SimulationResources.cs), and the filters of simulation_interfaces'
// EntityFilters (tags, bounds). Nothing in here knows MuJoCo or ROS.
//
//   {
//     "spawnable_paths": ["/dir", ...],     walked for .urdf .stl .obj (what can be spawned)
//     "world_paths":     ["/dir", ...],     walked for scene JSON and SDF worlds
//     "named_poses": [ { "name": "charger", "description": "..", "tags": [".."],
//                        "position": [x, y, z], "orientation": [x, y, z, w] or "rpy": [r, p, y],
//                        "bounds": { "type": "box", "min": [..], "max": [..] }
//                               or { "type": "sphere", "center": [..], "radius": r } } ]
//   }
// Coordinates are ROS ones (z up, metres, radians). The file's "settings" (the Unity
// simulator's physics and frame rates) are not read: this simulator has parameters for those.
#pragma once

#include <array>
#include <string>
#include <vector>

#include "mujoco_ros2_sim_core/scene.hpp"

namespace mujoco_sim
{
namespace resources
{

using Vec3 = std::array<double, 3>;

// simulation_interfaces/Bounds, with its numbers for the types.
struct Bounds
{
  static constexpr int kEmpty = 0, kBox = 1, kConvexHull = 2, kSphere = 3;
  int               type{kEmpty};
  std::vector<Vec3> points;  // box: upper corner, lower corner; sphere: centre, (radius, 0, 0); hull: its points
};

struct NamedPose
{
  std::string              name, description;
  std::vector<std::string> tags;
  Vec3                     position{0.0, 0.0, 0.0};
  std::array<double, 4>    orientation{0.0, 0.0, 0.0, 1.0};  // x y z w
  Bounds                   bounds;
};

struct Config
{
  std::vector<std::string> spawnable_paths, world_paths;
  std::vector<NamedPose>   named_poses;
  std::string              path;      // the file it was read from; empty when there is none
  std::string              error;     // why a file that was named could not be used
  std::vector<std::string> warnings;  // entries left out
};

// The configuration of a JSON text. Throws std::runtime_error when it is not JSON.
Config parseConfig(const std::string &text);

// The file named, or else the one the environment's SIMULATION_RESOURCES_CONFIG names. No
// file at all is not an error (everything is empty); a file named that cannot be read or
// parsed leaves everything empty and says so in 'error'.
Config loadConfig(const std::string &path);

// TagsFilter: no tags wanted matches everything; mode 0 any of them, 1 all of them.
bool knownTagMode(const std::vector<std::string> &wanted, int mode);
bool matchesTags(const std::vector<std::string> &have, const std::vector<std::string> &wanted, int mode);

// How many points a filter's bounds need (box and sphere 2, hull 3); 0 for a type not known.
size_t pointsNeeded(int bounds_type);
// Whether the bounds (not empty, with the points they need) meet the box from 'low' to 'high'.
// A hull is tried with GJK, as in the Unity simulator: flat and thin hulls are taken as they are.
bool overlaps(const Bounds &bounds, const Vec3 &low, const Vec3 &high);

struct Spawnable
{
  std::string path, description;
};
// The files that can be spawned under the configured paths and the request's sources (a
// directory, walked; a file; either may be a file:// URI). What could not be read, and that
// the walk stopped at 2000 files, goes to 'problems'.
std::vector<Spawnable> findSpawnables(const std::vector<std::string> &configured, const std::vector<std::string> &sources,
                                      std::vector<std::string> &problems);

struct World
{
  std::string              path, name, description;
  std::vector<std::string> tags;
};
// A world as it is told of: the name, description and tags its file gives, or else the
// file's name and how many objects it has (as the Unity simulator says it).
World describeWorld(const scene::Scene &scene, const std::string &fallback_name);
// The same for worlds: the .json files that are scene JSON and the .sdf / .world files that
// are SDF worlds.
std::vector<World> findWorlds(const std::vector<std::string> &configured, const std::vector<std::string> &sources,
                              std::vector<std::string> &problems);

// "file://" and the absolute path.
std::string fileUri(const std::string &path);

}  // namespace resources
}  // namespace mujoco_sim
