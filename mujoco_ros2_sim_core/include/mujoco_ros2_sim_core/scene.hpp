// The scenery of a world given to /load_world: the Unity simulator's scene JSON and SDF
// worlds, as objects in the world's (ROS) frame, some of them moving along waypoints.
//
// After the Unity simulator's ObjectSpawner (scene JSON), SdfWorld/SdfWorldImporter (SDF)
// and WaypointMover. The scene JSON is in Unity's coordinates (x right, y up, z ahead, left-
// handed) and is turned into ROS ones here: a Unity position (x, y, z) is ROS (z, -x, y).
// Nothing in here knows MuJoCo or ROS.
#pragma once

#include <array>
#include <string>
#include <vector>

#include "mujoco_ros2_sim_core/urdf_to_mjcf.hpp"

namespace mujoco_sim
{
namespace scene
{

enum class Shape
{
  Box,        // size: the three edge lengths
  Ellipsoid,  // size: the three radii (a Unity sphere scaled unevenly is one)
  Cylinder,   // size: radius, half length; along the object's z
  Capsule,    // size: radius, half length of the straight part; along the object's z
  Mesh,
  Light,      // no shape: a light at the object's place, shining along its x ('light')
};

struct Waypoint
{
  std::array<double, 3> position{0.0, 0.0, 0.0};
  double                yaw{0.0};   // [rad] about the world's z
  double                time{0.0};  // [s] from the start of the path; not used when the speed is given
};

struct Object
{
  std::string           name;  // "Cube_0", "Mesh_3", "PointLight_4", ...: the Unity simulator's names
  std::string           light;  // of a Light: "directional", "point" or "spot"
  bool                  coloured{false};  // the scene gives it a colour
  std::array<double, 4> rgba{0.8, 0.8, 0.8, 1.0};  // of a box, a ball ... when coloured; a light's is always taken (white unless given)
  Shape                 shape{Shape::Box};
  Pose                  pose;  // of the object in the world
  std::array<double, 3> size{1.0, 1.0, 1.0};
  std::array<double, 3> offset{0.0, 0.0, 0.0};  // of the shape in the object's frame
  std::string           mesh_path;
  bool                  mesh_y_up{true};  // the file's axes as /spawn_entity takes them; false: as they are (SDF)
  std::array<double, 3> mesh_scale{1.0, 1.0, 1.0};  // on the mesh in the object's frame
  // Two or more waypoints: the object moves along them (and pushes what is in its way).
  std::vector<Waypoint> waypoints;
  bool                  pingpong{false};  // back and forth, not round and round
  bool                  use_times{false};
  double                speed{1.0};  // [m/s] when the waypoints' times are not used
};

struct Scene
{
  std::string              name, description;
  std::vector<std::string> tags;
  std::vector<Object>      objects;
  std::vector<std::string> messages;  // what was left out or taken differently
  bool                     missing_assets{false};
  bool                     unsupported_elements{false};
};

// The Unity simulator's scene JSON. False with 'error' when it is not one.
bool parseSceneJson(const std::string &text, Scene &scene, std::string &error);

// An SDF world: its static models (box, cylinder, sphere, plane, mesh; includes looked up
// under 'model_roots'), and its actors with a trajectory as moving objects. 'base_dir' is
// where the world file is (for relative mesh paths); empty for a string.
bool parseSdfWorld(const std::string &xml, const std::string &base_dir, const std::vector<std::string> &model_roots,
                   Scene &scene, std::string &error);

// Where to look for model:// includes: beside the world file, its models/ directory, and
// GZ_SIM_RESOURCE_PATH and GAZEBO_MODEL_PATH of the environment.
std::vector<std::string> modelSearchRoots(const std::string &world_dir);

// An object's way along its waypoints.
class Motion
{
public:
  explicit Motion(const Object &object);
  bool valid() const { return waypoints_.size() >= 2; }
  // Where it is 'elapsed' seconds after the start: between two waypoints in a straight
  // line, turning the shorter way.
  Pose at(double elapsed) const;

private:
  std::vector<Waypoint> waypoints_;
  std::vector<double>   times_;  // when each waypoint is reached
  double                total_{0.0};
  bool                  pingpong_{false};
};

// The scene as a part of the MuJoCo model. Every object is a body of the world named
// "@scene/<object>" (a mesh: "@scene/<object>/mesh"); one that moves is a mocap body.
struct SceneModel
{
  RobotModel model;  // assets and bodies; named "@scene"
  struct Mover
  {
    std::string body;
    Motion      motion;
  };
  std::vector<Mover>       movers;
  std::vector<std::string> messages;
  bool                     missing_assets{false};
};

constexpr const char *kScenePrefix = "@scene";

SceneModel sceneToMjcf(const Scene &scene, const MeshOptions &mesh_options);

}  // namespace scene
}  // namespace mujoco_sim
